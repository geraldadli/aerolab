import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const calmPath='docs/trainer-350w-main-wheel-clearance.json';
const crosswindPath='docs/trainer-350w-main-wheel-crosswind.json';
const outputPath='docs/trainer-350w-climb-entry-yaw-audit.json';
const radiansToDegrees=180/Math.PI;
const readRepo=file=>read(path.join(repo,file));

async function replay({runtime,files,config,reference,wind,archived}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb,climbGuidance},
    {runCalmTakeoff,takeoffCommand},{calibratedAirLoads},{propulsionLoads},{actuatorRamp,ACTUATOR_LIMITS},
    {wheelContactLoads},{airRelativeVelocityBody,eulerFromQuaternion,worldToBody},{cross},
    {steadyClimbEnvironment},{markWingWakeRotation},{returnToPathCommand},{refineClimbLateralCommand}]=await Promise.all([
      'trainer-3d','calibrated-ground','calm-climb','calm-takeoff','calibrated-air','trainer-propulsion',
      'flight-actuators','wheel-contact','rigid-body','ground-math','climb-crosswind','trainer-installation',
      'path-guidance','lateral-allocation'].map(load));
  const {mode,step,airStepS,schedule,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  function createModel(wakeMode){
    return createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',
      pitchRateTaper:true,stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
      installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
        swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
      installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
        swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:wakeMode,wingWakeBound:bound}});
  }
  const model=createModel(mode);
  const {takeoff,mission}=model;
  assert.equal(takeoff.controller.rotationSpeedMs,11);
  assert.equal(takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(mission.maxHeadingDeg,3);
  const settings={maxSubstepS:step,takeoffCrosswindMs:wind};
  const reproducesFailure=mode==='advancing'&&wind>0;
  const climb=reproducesFailure?runCalmClimb(model,{...settings,airStepS,observationEndS:15}):null;
  const ground=climb?.baseline??runCalmTakeoff(takeoff,settings);
  const trace=climb?.trace??ground.trace;
  assert.ok(trace.length>0&&trace.every(row=>row.phase!=='climb'));
  assert.equal(ground.ok,true,ground.reason);
  assert.deepEqual(ground.rotation,archived.rotation);
  assert.deepEqual(ground.rotationEstablished,archived.rotationEstablished);
  assert.deepEqual(ground.environment.windWorldMs,[0,wind,0]);
  const otherMode=mode==='advancing'?'static':'advancing';
  const otherEnvironment=steadyClimbEnvironment(createModel(otherMode).takeoff.environment,wind);
  markWingWakeRotation(otherEnvironment.installation,ground.rotation.timeS);

  function pose(state){
    const [bankDeg,pitchDeg,headingDeg]=eulerFromQuaternion(state.orientationBodyToWorld).map(v=>v*radiansToDegrees);
    const [u,v,w]=airRelativeVelocityBody(state,ground.environment.windWorldMs);
    const [vx,vy]=state.velocityWorldMs;
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],crossTrackM:state.positionWorldM[1],
      heightM:-state.positionWorldM[2],lateralMs:vy,airspeedMs:Math.hypot(u,v,w),groundTrackDeg:Math.atan2(vy,vx)*radiansToDegrees,
      betaDeg:Math.atan2(v,Math.hypot(u,w))*radiansToDegrees,bankDeg,pitchDeg,headingDeg,
      bodyYawRateDegS:state.angularVelocityBodyRadS[2]*radiansToDegrees};
  }
  function frame(row){
    const {state,actuators,command,noseSteeringRad}=row;
    const gear=bench.gearProfile.gear;
    const air=(controls=actuators,environment=ground.environment)=>calibratedAirLoads(bench.air,state,environment,controls);
    const achievedAir=air(),centered={...actuators,rudderDeg:0},centeredAir=air(centered);
    const prop=propulsionLoads(takeoff.propulsion,state,ground.environment,actuators.throttle);
    const wheel=wheelContactLoads(gear,state,0,noseSteeringRad);
    const straightWheel=wheelContactLoads(gear,state);
    const wheelLoads=wheel.contacts.map((contact,i)=>({id:contact.id,gapM:contact.gapM,normalN:contact.normalN,
      yawNm:cross(gear.wheels[i].offsetBodyM,worldToBody(state.orientationBodyToWorld,contact.forceWorldN))[2]}));
    assert.ok(Math.abs(wheelLoads.reduce((sum,w)=>sum+w.yawNm,0)-wheel.momentBodyNm[2])<1e-9);
    const rudderIncrementNm=achievedAir.momentBodyNm[2]-centeredAir.momentBodyNm[2];
    const finYawNm=centeredAir.installation.tailSwirl.verticalTail.yawNm;
    const {min,max}=ACTUATOR_LIMITS.rudderDeg;
    const rudderLimitsYawNm=[min,max].map(rudderDeg=>air({...centered,rudderDeg}).momentBodyNm[2]-centeredAir.momentBodyNm[2]);
    const alternateCentered=air(centered,otherEnvironment);
    return {...pose(state),phase:row.phase,commandPhase:command?.commandPhase,centerline:command?.centerline,
      steeringTargetDeg:(command?.noseSteeringTargetRad??0)*radiansToDegrees,steeringDeg:noseSteeringRad*radiansToDegrees,
      rudderRequestedDeg:command?.requested.rudderDeg,rudderDeg:actuators.rudderDeg,rudderLimitsYawNm,
      rudderPositionLimited:row.actuatorStatus?.saturated.rudderDeg??false,rudderRateLimited:row.actuatorStatus?.rateLimited.rudderDeg??false,
      betaFeedbackRadS2:command?.betaFeedbackRadS2,powerW:prop.electricalPowerW,wheelLoads,
      yaw:{finSwirlCenteredNm:finYawNm,otherAirCenteredNm:centeredAir.momentBodyNm[2]-finYawNm,rudderIncrementNm,
        wheelNm:wheel.momentBodyNm[2],steeringIncrementNm:wheel.momentBodyNm[2]-straightWheel.momentBodyNm[2],
        propNm:prop.momentBodyNm[2],netNm:achievedAir.momentBodyNm[2]+wheel.momentBodyNm[2]+prop.momentBodyNm[2],
        alternateWake:{mode:otherMode,finSwirlCenteredNm:alternateCentered.installation.tailSwirl.verticalTail.yawNm,
          aeroChangeAtSameStateNm:air(actuators,otherEnvironment).momentBodyNm[2]-achievedAir.momentBodyNm[2]}}};
  }

  const rotationIndex=trace.findIndex(row=>row.timeS===ground.rotation.timeS);
  assert.ok(rotationIndex>0);
  const separation=ground.events.findLast(e=>e.type==='separation'&&e.timeBracketS[1]<=ground.liftoff.timeBracketS[1]+1e-9);
  const liftoff=pose(separation.state);
  assert.deepEqual(separation.timeBracketS,archived.liftoff.bracketS);
  assert.ok(Math.abs(liftoff.airspeedMs-archived.liftoff.airspeedMs)<1e-9);
  const rotationRow=trace[rotationIndex];
  assert.ok(rotationRow.contacts.filter(c=>c.id.startsWith('main')).every(c=>c.normalN>0));
  const entry=trace.at(-1);
  const climbGuidanceAtEntry=climbGuidance(model,entry.state,undefined,ground.environment);
  const basicCommand=takeoffCommand(takeoff,entry.state,entry.actuators,'airborne',climbGuidanceAtEntry,ground.environment);
  const pathCommand=returnToPathCommand(bench.body,bench.gravityMs2,takeoff.controller.rollAttitudeGain,
    entry.state,basicCommand,0,model.pathGuidance);
  const climbCommand=refineClimbLateralCommand(bench,entry.state,ground.environment,entry.actuators,pathCommand);
  const firstRamp=actuatorRamp(entry.actuators,climbCommand.requested,takeoff.controller.periodS);
  const entryPose=pose(entry.state);
  const corridorViolations=[['heading',entryPose.headingDeg,mission.maxHeadingDeg],['bank',entryPose.bankDeg,mission.maxBankDeg],
    ['crossTrack',entryPose.crossTrackM,mission.maxCrossTrackM]].filter(([,value,limit])=>Math.abs(value)>limit).map(([key])=>key);
  let firstClimbEvaluation=null;
  if(climb){
    const rejected=climb.rejectedClimbState;
    assert.equal(climb.reason,archived.reason);
    assert.equal(rejected.reason,'Straight-climb corridor exceeded.');
    assert.deepEqual(rejected.state,entry.state);
    assert.deepEqual(rejected.actuators,entry.actuators);
    assert.equal(entryPose.timeS,archived.stop.timeS);
    assert.equal(entryPose.headingDeg,archived.stop.headingDeg);
    assert.deepEqual(corridorViolations,['heading']);
    firstClimbEvaluation={reason:rejected.reason,elapsedSinceHandoffS:rejected.state.timeS-entry.state.timeS,
      acceptedClimbTicks:trace.filter(row=>row.phase==='climb').length};
  }
  const selectAtSpeed=speed=>trace.slice(0,rotationIndex+1).find(row=>row.airspeedMs>=speed);
  const milestones={
    at3Ms:frame(selectAtSpeed(3)),at7Ms:frame(selectAtSpeed(7)),at9Ms:frame(selectAtSpeed(9)),at10_5Ms:frame(selectAtSpeed(10.5)),
    rotationCommand:frame(rotationRow),firstRotationTick:frame(trace[rotationIndex+1]),
    establishedRotation:frame(trace.find(row=>row.timeS===ground.rotationEstablished.timeS)),
    firstAirborneTick:frame(trace.find(row=>row.timeS===ground.liftoff.timeBracketS[1])),
    climbEntry:frame(entry),
  };
  const phases=['accelerate','rotate','airborne'].map(phase=>{
    const rows=trace.filter(row=>row.command?.commandPhase===phase);
    return {phase,ticks:rows.length,rudderRateLimitedTicks:rows.filter(row=>row.actuatorStatus.rateLimited.rudderDeg).length,
      rudderPositionLimitedTicks:rows.filter(row=>row.actuatorStatus.saturated.rudderDeg).length,
      rudderRequestedRangeDeg:[Math.min(...rows.map(row=>row.command.requested.rudderDeg)),Math.max(...rows.map(row=>row.command.requested.rudderDeg))]};
  });
  const plotSamples=trace.filter((row,index)=>index%5===0||index===rotationIndex||row===entry).map(row=>({
    timeS:row.timeS,phase:row.phase,crossTrackM:row.state.positionWorldM[1],lateralMs:row.state.velocityWorldMs[1],
    headingDeg:row.headingDeg,airspeedMs:row.airspeedMs,rudderDeg:row.actuators.rudderDeg,rudderRequestedDeg:row.command?.requested.rudderDeg??0,
    steeringDeg:row.noseSteeringRad*radiansToDegrees,noseLoadN:row.contacts.find(c=>c.id==='nose').normalN}));
  const result={mode,windFrom:wind>0?'left':wind<0?'right':'calm',wind,step,airStepS,archivedOutcome:archived.reason,
    milestones,liftoff,phases,corridorViolations,firstClimbEvaluation,firstClimbCommand:{guidance:climbGuidanceAtEntry,
      pathGuidance:climbCommand.pathGuidance,rudderRequestedDeg:climbCommand.requested.rudderDeg,
      rudderIfTickCompletedDeg:firstRamp.achieved.rudderDeg,rudderRateLimitedIfTickCompleted:firstRamp.rateLimited.rudderDeg},
    plotSamples};
  console.log(JSON.stringify({mode,wind,step,rotation:milestones.rotationCommand.crossTrackM,entry:entryPose.headingDeg,corridorViolations}));
  return result;
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const calm=readRepo(calmPath),crosswind=readRepo(crosswindPath);
  for(const archive of [calm,crosswind]){
    assert.equal(archive.level,.10);
    assert.equal(archive.lateRollW,122.5);
    assert.equal(archive.rotationTriggerMs,11);
    assert.equal(archive.clearanceDistanceToleranceM,.05);
    assert.equal(archive.problem4Closed,false);
    for(const [file,hash] of Object.entries(archive.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const cases=calm.runs.flatMap(reference=>{
    const winds=reference.mode==='advancing'?[.10,0,-.10]:[.10];
    return winds.map(wind=>({reference,wind,archived:wind===0?reference:
      crosswind.runs.find(r=>r.mode===reference.mode&&r.step===reference.step&&r.wind===wind)}));
  });
  const runs=await withTrainerRuntime('trainer-climb-entry-yaw-audit-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    return Promise.all(cases.map(input=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,...input}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Trainer climb entry audit worker exited '+code));});
    })));
  });
  assert.equal(runs.filter(run=>run.firstClimbEvaluation!==null).length,2);
  const sources=new Set([...Object.keys(calm.sourceSha256),...Object.keys(crosswind.sourceSha256),calmPath,crosswindPath,
    'simulation/runtime/path-guidance.js','simulation/runtime/lateral-allocation.js','scripts/audit-trainer-crosswind-climb-entry.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,clearanceDistanceToleranceM:.05,
    lateRollW:122.5,lowerToUpperWingWakeFraction:.10,climbLimits:{headingDeg:3,bankDeg:3,crossTrackM:2},
    notes:['Positive cross-track and heading are to the right. Positive wind moves the air toward the right.',
      'Rotation command frame is the state before the first rotation tick. Requested controls in a frame acted over the preceding 10 ms tick.',
      'The alternate wake comparison holds state, achieved controls, wind and wing wake settings fixed and changes only fin swirl transport.',
      'The three reference configurations finish at the takeoff-to-climb handoff. Only the two left-wind advancing-flow replays evaluate the actual climb entry.'],
    runs,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
