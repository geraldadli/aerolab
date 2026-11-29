import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const calmPath='docs/trainer-350w-main-wheel-clearance.json';
const baselinePath='docs/trainer-350w-sideslip-blend.json';
const outputPath='docs/trainer-350w-early-rudder-steering.json';
const thresholdsMs=[.5,1.5,2.5];
const baselineThresholdMs=3,sideslipBlendS=1.10,rotationTriggerMs=11,clearanceToleranceM=.05;
const radiansToDegrees=180/Math.PI;
const readRepo=file=>read(path.join(repo,file));

function stageGroundRudderReplay(runtime){
  edit('calm-takeoff.js',[
    ["'centerlineGuidance','benchPower'].includes(key)", "'centerlineGuidance','benchPower','sideslipBlendS','groundRudderEnableMs'].includes(key)"],
    ['centerlineGuidance=null,benchPower=null}=options;', 'centerlineGuidance=null,benchPower=null,sideslipBlendS=0,groundRudderEnableMs=3}=options;\n  if(!Number.isFinite(sideslipBlendS)||sideslipBlendS<0)throw new RangeError("Invalid sideslip blend duration.");\n  if(!Number.isFinite(groundRudderEnableMs)||groundRudderEnableMs<0.5||groundRudderEnableMs>3)throw new RangeError("Unsupported ground rudder enable speed.");'],
    ['pitchRateTaper,centerlineGuidance,groundPitch:', 'pitchRateTaper,centerlineGuidance,sideslipBlendS,groundRudderEnableMs,groundPitch:'],
    ["}else if(phase==='accelerate'&&v.speed>=g.enableMs){", "}else if(phase==='accelerate'&&v.speed>=c.groundRudderEnableMs){"],
    ['phase,guidance=null,environment=model.environment){', 'phase,guidance=null,environment=model.environment,rotationTimeS=null){'],
    ['return commandForEnvironment(model,state,actuators,phase,guidance,environment);', 'return commandForEnvironment(model,state,actuators,phase,guidance,environment,null,0,rotationTimeS);'],
    ['handoff=null,noseSteeringRad=0){','handoff=null,noseSteeringRad=0,rotationTimeS=handoff?.timeS??null){'],
    ["  const betaFeedbackRadS2=phase==='accelerate'?0:\n    clamp(12*beta,-0.35,0.35);",
      `  let sideslipBlend=phase==='accelerate'?0:1;
  if(phase!=='accelerate'&&c.sideslipBlendS>0){
    if(!Number.isFinite(rotationTimeS))throw new RangeError('Sideslip blend requires the rotation command time.');
    const fraction=clamp((state.timeS-rotationTimeS)/c.sideslipBlendS,0,1);
    sideslipBlend=fraction*fraction*(3-2*fraction);
  }
  const betaFeedbackRadS2=phase==='accelerate'?0:sideslipBlend*clamp(12*beta,-0.35,0.35);`],
    ['noseSteeringTargetRad,betaFeedbackRadS2,handoffBlend', 'noseSteeringTargetRad,sideslipBlend,betaFeedbackRadS2,handoffBlend'],
  ]);
  edit('calm-climb.js',[
    ["takeoffCommand(t,s,actuators,'airborne',guidance,environment);", "takeoffCommand(t,s,actuators,'airborne',guidance,environment,baseline.rotation.timeS);"],
  ]);
  function edit(name,replacements){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(source.split(before).length,2,'Expected one ground rudder insertion point in '+name+': '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

async function replay({runtime,files,config,reference,archived,wind,thresholdMs,clearanceRun}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{runCalmTakeoff},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{assessCrosswindClimb}]=await Promise.all([
      'trainer-3d','calibrated-ground','calm-climb','calm-takeoff','aircraft-clearance','flight-site',
      'rigid-body','wheel-contact','crosswind-assessment'].map(load));
  const {mode,step,airStepS,schedule,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model=createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,sideslipBlendS,groundRudderEnableMs:thresholdMs,
    pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,stabilizeClimbLimit:true,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound}});
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.controller.sideslipBlendS,sideslipBlendS);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.takeoff.controller.groundPitch.enableMs,3);
  assert.deepEqual([model.mission.maxHeadingDeg,model.mission.maxBankDeg,model.mission.maxCrossTrackM,model.mission.planeHeightM],[3,3,2,15]);
  const settings={maxSubstepS:step,takeoffCrosswindMs:wind};
  const run=clearanceRun?runCalmClimb(model,{...settings,airStepS,stopAfter:'clearance',observationEndS:15}):null;
  const ground=run?.baseline??runCalmTakeoff(model.takeoff,{...settings,maxTimeS:5});
  const trace=run?.trace??ground.trace;
  assert.deepEqual(ground.environment.windWorldMs,[0,wind,0]);
  const {rotation}=ground;
  const atRotation=rotation?trace.find(row=>row.timeS===rotation.timeS):null;
  if(rotation)assert.ok(atRotation&&rotation.airspeedMs>=rotationTriggerMs);
  const firstRudderIndex=trace.findIndex(row=>row.command?.commandPhase==='accelerate'&&row.command.requested.rudderDeg!==0);
  const firstSteering=trace.find(row=>row.command?.commandPhase==='accelerate'&&row.noseSteeringRad!==0);
  const firstRudder=trace[firstRudderIndex];
  if(firstRudder){
    const before=trace[firstRudderIndex-1];
    assert.ok(before.airspeedMs>=thresholdMs&&trace[firstRudderIndex-2].airspeedMs<thresholdMs);
  }
  const roll=trace.filter(r=>r.timeS<=(rotation?.timeS??ground.state.timeS));
  const bothMainsLoaded=!!atRotation&&atRotation.contacts.filter(c=>c.id.startsWith('main')).every(c=>c.normalN>0)&&
    !ground.events.some(e=>e.type==='unload'&&e.wheel.startsWith('main')&&e.phase==='accelerate'&&e.timeBracketS[1]<=rotation.timeS+1e-10);
  const separation=ground.liftoff?ground.events.findLast(e=>e.type==='separation'&&e.timeBracketS[1]<=ground.liftoff.timeBracketS[1]+1e-9):null;
  if(separation)assert.ok(wheelContactLoads(bench.gearProfile.gear,separation.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  const entryPose=pose(ground.state);
  const climbRows=trace.filter(row=>row.phase==='climb');
  const firstClimb=climbRows[0]??null;
  const departure=rotation?trace.filter(row=>row.timeS>rotation.timeS):[];
  for(const row of departure){
    const fraction=Math.max(0,Math.min(1,(row.timeS-model.takeoff.controller.periodS-rotation.timeS)/sideslipBlendS));
    assert.ok(Math.abs(row.command.sideslipBlend-fraction*fraction*(3-2*fraction))<1e-8);
  }

  let finish=null,tracking=null,passes=null,stop=null;
  if(run){
    const site=createFlightSite(),pathCheck=wind===0?null:assessCrosswindClimb(run);
    const assessment=pathCheck?.site.samples?pathCheck.site:assessFlightSite(run.envelope,site,trace,{sourceRunOk:run.ok});
    const geometry=prepareCollisionGeometry(run.envelope),obstacle=site.obstacles[0],passage=assessment.passages[0];
    const {clearanceEvent}=run;
    const recordedM=clearanceEvent?.positionWorldM[0]??null;
    const interpolatedM=crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(run.envelope,state,15).cleared);
    const obstacleExitM=crossing(passage?.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>obstacle.maxWorldM[0]+site.contactMarginM);
    const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
    const fullClearance=!!(ground.ok&&run.sustained&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&assessment.ok&&
      obstacleExitM!==null&&holdS>=model.mission.clearanceHoldS-1e-8);
    finish={recordedM,interpolatedM,obstacleExitM,holdS,siteStatus:assessment.status,siteFailure:assessment.failure,
      minimumLateralMarginM:assessment.minimumLateralMarginM,fullClearance};
    tracking=pathCheck?{accepted:pathCheck.accepted,settleTimeS:pathCheck.settleTimeS,
      final:pathCheck.final,controlsValid:pathCheck.controlsValid,saturationSamples:pathCheck.saturationSamples,reasons:pathCheck.reasons}:null;
    const rejected=ground.rejectedAirStage??run.rejectedClimbState;
    stop=pose(rejected?.state??run.state);
    passes=bothMainsLoaded&&fullClearance&&(tracking?.accepted??true);
  }
  const result={mode,wind,windFrom:wind>0?'left':wind<0?'right':'calm',step,airStepS,thresholdMs,clearanceRun,
    ground:{ok:ground.ok,reason:ground.reason,rotation,rotationEstablished:ground.rotationEstablished,bothMainsLoaded,
      wheelsAtRotation:atRotation?.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))??null,
      peakAbsDriftM:Math.max(...roll.map(row=>Math.abs(row.state.positionWorldM[1]))),
      rotationHeadingDeg:atRotation?.headingDeg??null,rotationLateralMs:atRotation?.state.velocityWorldMs[1]??null,
      firstRudder:firstRudder?{commandAt:pose(trace[firstRudderIndex-1].state),requestedDeg:firstRudder.command.requested.rudderDeg,
        achievedDeg:firstRudder.actuators.rudderDeg}:null,
      firstSteering:firstSteering?{timeS:firstSteering.timeS,steeringDeg:firstSteering.noseSteeringRad*radiansToDegrees}:null,
      rudderPositionLimitedTicks:roll.filter(r=>r.actuatorStatus?.saturated.rudderDeg).length,
      rudderRateLimitedTicks:roll.filter(r=>r.actuatorStatus?.rateLimited.rudderDeg).length,
      lastWheelSeparation:separation?{wheel:separation.wheel,bracketS:separation.timeBracketS,...pose(separation.state)}:null},
    transition:{entry:entryPose,firstClimbBlend:firstClimb?.command.sideslipBlend??null,acceptedClimbTicks:climbRows.length},
    finish,tracking,passes,reason:run?.reason??ground.reason,stop,
    archived:{groundRudderEnableMs:baselineThresholdMs,rotationOffsetM:archived.ground.rotation.positionWorldM[1],entry:archived.transition.entry,
      clearanceM:archived.finish.interpolatedM,settleTimeS:archived.tracking?.settleTimeS??null,passes:archived.passes}};
  console.log(JSON.stringify({mode,wind,step,thresholdMs,clearanceRun,rotationOffsetM:rotation?.positionWorldM[1],
    entryHeading:entryPose.headingDeg,entryOffsetM:entryPose.crossTrackM,bothMainsLoaded,reason:result.reason,
    clearanceM:finish?.interpolatedM,settleTimeS:tracking?.settleTimeS,passes}));
  return result;

  function pose(state){
    const [bankDeg,pitchDeg,headingDeg]=eulerFromQuaternion(state.orientationBodyToWorld).map(value=>value*radiansToDegrees);
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],crossTrackM:state.positionWorldM[1],lateralMs:state.velocityWorldMs[1],
      headingDeg,bankDeg,pitchDeg,airspeedMs:Math.hypot(...airRelativeVelocityBody(state,ground.environment.windWorldMs))};
  }
  function crossing(bracket,predicate){
    if(!bracket)return null;
    const i=trace.findIndex(row=>row.timeS===bracket[1]);
    assert.ok(i>0);
    const {state:a}=trace[i-1],{state:b}=trace[i];
    assert.ok(!predicate(a)&&predicate(b));
    let low=0,high=1;
    for(let k=0;k<40;k++){
      const mid=(low+high)/2;
      if(predicate(interpolateSiteState(a,b,mid)))high=mid;
      else low=mid;
    }
    return interpolateSiteState(a,b,high).positionWorldM[0];
  }
}

function compareSteps(runs){
  return runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.wind===a.wind);
    assert.ok(b);
    const distanceKeys=['recordedM','interpolatedM','obstacleExitM'];
    const differencesM=Object.fromEntries(distanceKeys.map(key=>[key,a.finish[key]!==null&&b.finish[key]!==null?
      Math.abs(a.finish[key]-b.finish[key]):null]));
    const anyClearance=distanceKeys.some(key=>a.finish[key]!==null||b.finish[key]!==null);
    const clearanceWithinTolerance=anyClearance?Object.values(differencesM).every(d=>d!==null&&d<=clearanceToleranceM):null;
    const sameOutcome=a.reason===b.reason&&a.finish.siteStatus===b.finish.siteStatus&&a.finish.fullClearance===b.finish.fullClearance&&
      a.ground.bothMainsLoaded===b.ground.bothMainsLoaded&&a.passes===b.passes;
    return {mode:a.mode,wind:a.wind,differencesM,clearanceWithinTolerance,sameOutcome,
      passes:sameOutcome&&a.passes&&b.passes&&clearanceWithinTolerance===true};
  });
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const calm=readRepo(calmPath),baseline=readRepo(baselinePath);
  assert.equal(baseline.selectedDurationS,sideslipBlendS);
  assert.equal(baseline.rotationTriggerMs,rotationTriggerMs);
  assert.equal(baseline.clearanceDistanceToleranceM,clearanceToleranceM);
  assert.equal(baseline.problem4Closed,false);
  for(const [file,hash] of Object.entries(baseline.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const baselineRuns=[...baseline.screening.filter(run=>run.durationS===sideslipBlendS),...baseline.confirmation];
  const cases=calm.runs.flatMap(reference=>[-.10,0,.10].map(wind=>({reference,wind,
    archived:baselineRuns.find(r=>r.mode===reference.mode&&r.step===reference.step&&r.wind===wind)})));
  assert.equal(cases.length,12);
  assert.ok(cases.every(input=>input.archived));
  const {screening,scores,selectedThresholdMs,confirmation}=await withTrainerRuntime('trainer-early-rudder-steering-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stageGroundRudderReplay(runtime);
    const leftWinds=cases.filter(({wind})=>wind>0);
    const screening=await Promise.all(leftWinds.flatMap(input=>thresholdsMs.map(thresholdMs=>launch({...input,thresholdMs,clearanceRun:false}))));
    const scores=thresholdsMs.map(thresholdMs=>{
      const rows=screening.filter(row=>row.thresholdMs===thresholdMs);
      return {thresholdMs,validDeparture:rows.every(row=>row.ground.ok&&row.ground.bothMainsLoaded),
        worstPeakDriftM:Math.max(...rows.map(row=>row.ground.peakAbsDriftM))};
    }).sort((a,b)=>Number(b.validDeparture)-Number(a.validDeparture)||a.worstPeakDriftM-b.worstPeakDriftM||b.thresholdMs-a.thresholdMs);
    const selectedThresholdMs=scores[0].thresholdMs;
    console.log(JSON.stringify({selectedThresholdMs,scores}));
    const confirmation=await Promise.all(cases.map(input=>launch({...input,thresholdMs:selectedThresholdMs,clearanceRun:true})));
    return {screening,scores,selectedThresholdMs,confirmation};

    function launch(input){
      return new Promise((resolve,reject)=>{
        const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,...input}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Ground rudder replay worker exited '+code));});
      });
    }
  });
  const comparisons=compareSteps(confirmation);
  const sources=new Set([...Object.keys(baseline.sourceSha256),baselinePath,'scripts/test-trainer-early-rudder-steering.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs,sideslipBlendS,
    clearanceDistanceToleranceM:clearanceToleranceM,lateRollW:baseline.lateRollW,lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,
    baselineThresholdMs,thresholdsMs,selectedThresholdMs,screening,scores,confirmation,comparisons,
    passes:comparisons.every(c=>c.passes),sourceSha256,
    scope:'Research replays. Select the earlier rudder threshold by lowest worst peak left-wind ground-roll drift among settings that retain loaded main wheels and finish the takeoff handoff. Test that threshold in calm air and both 0.10 m/s crosswinds. Use the existing nose-wheel steering and the 1.10 s sideslip ramp.'};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({selectedThresholdMs,passes:report.passes}));
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
