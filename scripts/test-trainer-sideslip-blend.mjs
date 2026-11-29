import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const calmPath='docs/trainer-350w-main-wheel-clearance.json';
const crosswindPath='docs/trainer-350w-main-wheel-crosswind.json';
const auditPath='docs/trainer-350w-climb-entry-yaw-audit.json';
const outputPath='docs/trainer-350w-sideslip-blend.json';
const durationsS=[.35,.75,1.10];
const rotationTriggerMs=11,clearanceToleranceM=.05,observationEndS=15;
const degrees=180/Math.PI;
const readRepo=file=>read(path.join(repo,file));

function stageSideslipBlend(runtime){
  edit('calm-takeoff.js',[
    ["'centerlineGuidance','benchPower'].includes(key)", "'centerlineGuidance','benchPower','sideslipBlendS'].includes(key)"],
    ['centerlineGuidance=null,benchPower=null}=options;', 'centerlineGuidance=null,benchPower=null,sideslipBlendS=0}=options;\n  if(!Number.isFinite(sideslipBlendS)||sideslipBlendS<0)throw new RangeError("Invalid sideslip blend duration.");'],
    ['pitchRateTaper,centerlineGuidance,groundPitch:', 'pitchRateTaper,centerlineGuidance,sideslipBlendS,groundPitch:'],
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
      assert.equal(source.split(before).length,2,'Expected one sideslip blend insertion point in '+name+': '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

async function replay({runtime,files,config,reference,archived,wind,durationS}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{assessCrosswindClimb}]=await Promise.all([
      'trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','flight-site','rigid-body','wheel-contact','crosswind-assessment'].map(load));
  const {mode,step,airStepS,schedule,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model=createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,sideslipBlendS:durationS,
    pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,stabilizeClimbLimit:true,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound}});
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.mission.planeHeightM,15);
  assert.deepEqual([model.mission.maxHeadingDeg,model.mission.maxBankDeg,model.mission.maxCrossTrackM],[3,3,2]);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS,takeoffCrosswindMs:wind});
  const {baseline,trace,envelope,clearanceEvent}=run;
  const {rotation}=baseline;
  assert.deepEqual(rotation,archived.rotation);
  assert.deepEqual(baseline.environment.windWorldMs,[0,wind,0]);
  const atRotation=trace.find(r=>r.timeS===rotation.timeS);
  assert.deepEqual(atRotation.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM})),archived.wheelsAtRotation);
  const bothMainsLoaded=atRotation.contacts.filter(c=>c.id.startsWith('main')).every(c=>c.normalN>0)&&
    !baseline.events.some(e=>e.type==='unload'&&e.wheel.startsWith('main')&&e.phase==='accelerate'&&e.timeBracketS[1]<=rotation.timeS+1e-10);
  const separation=baseline.liftoff?baseline.events.findLast(e=>e.type==='separation'&&e.timeBracketS[1]<=baseline.liftoff.timeBracketS[1]+1e-9):null;
  if(separation)assert.ok(wheelContactLoads(bench.gearProfile.gear,separation.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  const takeoffEntry=pose(baseline.state);
  const climbRows=trace.filter(row=>row.phase==='climb');
  const firstRotation=trace.find(row=>row.command?.commandPhase==='rotate');
  const firstClimb=climbRows[0];
  const afterCommand=trace.filter(row=>row.timeS>rotation.timeS);
  for(const row of afterCommand){
    const progress=Math.max(0,Math.min(1,(row.timeS-model.takeoff.controller.periodS-rotation.timeS)/durationS));
    assert.ok(Math.abs(row.command.sideslipBlend-progress*progress*(3-2*progress))<1e-8);
  }
  if(firstRotation)assert.equal(firstRotation.command.sideslipBlend,0);
  const stageFailure=baseline.rejectedAirStage??run.rejectedClimbState;
  const stop=pose(stageFailure?.state??run.state);
  const headingMarginDeg=model.mission.maxHeadingDeg-Math.abs(takeoffEntry.headingDeg);
  const pathCheck=wind===0?null:assessCrosswindClimb(run);
  const site=createFlightSite();
  const assessment=pathCheck?.site.samples?pathCheck.site:assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const geometry=prepareCollisionGeometry(envelope),obstacle=site.obstacles[0],passage=assessment.passages[0];
  const recordedM=clearanceEvent?.positionWorldM[0]??null;
  const interpolatedM=crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(envelope,state,model.mission.planeHeightM).cleared);
  const obstacleExitM=crossing(passage?.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>obstacle.maxWorldM[0]+site.contactMarginM);
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const fullClearance=!!(baseline.ok&&run.sustained&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&assessment.ok&&
    obstacleExitM!==null&&holdS>=model.mission.clearanceHoldS-1e-8);
  const result={mode,windFrom:wind>0?'left':wind<0?'right':'calm',wind,step,airStepS,durationS,
    ground:{rotation,rotationEstablished:baseline.rotationEstablished,bothMainsLoaded,
      lastWheelSeparation:separation?{wheel:separation.wheel,bracketS:separation.timeBracketS,...pose(separation.state)}:null},
    transition:{entry:takeoffEntry,headingMarginDeg,firstRotation:control(firstRotation),lastTakeoff:control(trace.find(r=>r.timeS===baseline.state.timeS)),
      firstClimb:control(firstClimb),acceptedClimbTicks:climbRows.length,peakClimbHeadingDeg:climbRows.length?
        Math.max(...climbRows.map(row=>Math.abs(row.headingDeg))):null},
    failedPhase:baseline.rejectedAirStage?.phase??(run.rejectedClimbState?'climb':run.ok?null:trace.at(-1).phase),
    reason:run.reason,stop,sustainedClimb:run.sustained,
    finish:{recordedM,interpolatedM,obstacleExitM,holdS,minimumLateralMarginM:assessment.minimumLateralMarginM,siteStatus:assessment.status,
      siteFailure:assessment.failure,fullClearance},
    tracking:pathCheck?{accepted:pathCheck.accepted,pathAccepted:pathCheck.pathAccepted,settleTimeS:pathCheck.settleTimeS,
      final:pathCheck.final,peakCrossTrackM:pathCheck.peakCrossTrackM,controlsValid:pathCheck.controlsValid,saturationSamples:pathCheck.saturationSamples,
      reasons:pathCheck.reasons}:null,
    passes:bothMainsLoaded&&fullClearance&&(pathCheck?.accepted??true),
    archived:{passes:archived.passes,clearanceM:archived.finish.interpolatedM,settleTimeS:archived.tracking?.settleTimeS??null,reason:archived.reason}};
  console.log(JSON.stringify({mode,wind,step,durationS,entryHeading:takeoffEntry.headingDeg,acceptedClimbTicks:climbRows.length,
    reason:run.reason,clearanceM:interpolatedM,pathSettleS:pathCheck?.settleTimeS,passes:result.passes}));
  return result;

  function pose(state){
    const [bankDeg,pitchDeg,headingDeg]=eulerFromQuaternion(state.orientationBodyToWorld).map(v=>v*degrees);
    const [u,v,w]=airRelativeVelocityBody(state,baseline.environment.windWorldMs);
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],crossTrackM:state.positionWorldM[1],heightM:-state.positionWorldM[2],
      lateralMs:state.velocityWorldMs[1],airspeedMs:Math.hypot(u,v,w),headingDeg,pitchDeg,bankDeg,
      sideslipDeg:Math.atan2(v,Math.hypot(u,w))*degrees};
  }
  function control(row){
    if(!row?.command)return null;
    return {timeS:row.timeS,blend:row.command.sideslipBlend,sideslipYawAccelerationRadS2:row.command.betaFeedbackRadS2,
      rudderRequestedDeg:row.command.requested.rudderDeg,rudderAchievedDeg:row.actuators.rudderDeg,
      rudderPositionLimited:row.actuatorStatus.saturated.rudderDeg,rudderRateLimited:row.actuatorStatus.rateLimited.rudderDeg};
  }
  function crossing(bracket,predicate){
    if(!bracket)return null;
    const i=trace.findIndex(row=>row.timeS===bracket[1]);
    assert.ok(i>0);
    const {state:a}=trace[i-1],{state:b}=trace[i];
    assert.ok(!predicate(a)&&predicate(b));
    let low=0,high=1;
    for(let k=0;k<40;k++){
      const f=(low+high)/2;
      if(predicate(interpolateSiteState(a,b,f)))high=f;
      else low=f;
    }
    return interpolateSiteState(a,b,high).positionWorldM[0];
  }
}

function compareSteps(runs){
  return runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.wind===a.wind&&r.durationS===a.durationS);
    assert.ok(b);
    const distanceKeys=['recordedM','interpolatedM','obstacleExitM'];
    const differencesM=Object.fromEntries(distanceKeys.map(key=>[key,a.finish[key]!==null&&b.finish[key]!==null?
      Math.abs(a.finish[key]-b.finish[key]):null]));
    const anyClearance=[a,b].some(r=>distanceKeys.some(key=>r.finish[key]!==null));
    const clearanceWithinTolerance=anyClearance?Object.values(differencesM).every(d=>d!==null&&d<=clearanceToleranceM):null;
    const sameOutcome=a.reason===b.reason&&a.failedPhase===b.failedPhase&&a.finish.siteStatus===b.finish.siteStatus&&
      a.finish.fullClearance===b.finish.fullClearance&&a.ground.bothMainsLoaded===b.ground.bothMainsLoaded&&a.passes===b.passes;
    return {mode:a.mode,wind:a.wind,durationS:a.durationS,differencesM,clearanceWithinTolerance,sameOutcome,
      passes:sameOutcome&&a.passes&&b.passes&&clearanceWithinTolerance===true};
  });
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const calm=readRepo(calmPath),crosswind=readRepo(crosswindPath),audit=readRepo(auditPath);
  for(const archive of [calm,crosswind,audit]){
    assert.equal(archive.rotationTriggerMs,rotationTriggerMs);
    assert.equal(archive.clearanceDistanceToleranceM,clearanceToleranceM);
    assert.equal(archive.problem4Closed,false);
    assert.equal(archive.lateRollW,122.5);
    assert.equal(archive.lowerToUpperWingWakeFraction??archive.level,.10);
    for(const [file,hash] of Object.entries(archive.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const baselineCases=calm.runs.flatMap(reference=>[-.10,0,.10].map(wind=>({reference,wind,archived:wind===0?reference:
    crosswind.runs.find(r=>r.mode===reference.mode&&r.step===reference.step&&r.wind===wind)})));
  const focus=({reference,wind})=>reference.mode==='advancing'&&wind>0;
  const {screening,selectedDurationS,confirmation}=await withTrainerRuntime('trainer-sideslip-blend-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stageSideslipBlend(runtime);
    const screening=await Promise.all(baselineCases.filter(focus).flatMap(input=>durationsS.map(durationS=>launch({...input,durationS}))));
    const passing=compareSteps(screening).filter(pair=>pair.passes);
    // Prefer the shortest ramp that clears every gate at both steps. Otherwise retest the
    // duration that completed the most climb ticks in its worse replay, breaking ties by heading margin.
    const best=durationsS.map(durationS=>{
      const rows=screening.filter(r=>r.durationS===durationS);
      return {durationS,ticks:Math.min(...rows.map(r=>r.transition.acceptedClimbTicks)),
        margin:Math.min(...rows.map(r=>r.transition.headingMarginDeg))};
    }).sort((a,b)=>b.ticks-a.ticks||b.margin-a.margin||a.durationS-b.durationS)[0];
    const selectedDurationS=passing.length?Math.min(...passing.map(pair=>pair.durationS)):best.durationS;
    console.log(JSON.stringify({selectedDurationS,passedScreening:passing.length>0}));
    const confirmation=await Promise.all(baselineCases.filter(input=>!focus(input)).map(input=>launch({...input,durationS:selectedDurationS})));
    return {screening,selectedDurationS,confirmation};

    function launch(input){
      return new Promise((resolve,reject)=>{
        const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,...input}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Sideslip replay worker exited '+code));});
      });
    }
  });
  const selectedRuns=[...screening.filter(r=>r.durationS===selectedDurationS),...confirmation];
  const comparisons=compareSteps(selectedRuns);
  assert.equal(screening.length,6);
  assert.equal(comparisons.length,6);
  const sources=new Set([calmPath,crosswindPath,auditPath,...Object.keys(audit.sourceSha256),'scripts/test-trainer-sideslip-blend.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs,clearanceDistanceToleranceM:clearanceToleranceM,observationEndS,
    lateRollW:122.5,lowerToUpperWingWakeFraction:.10,durationsS,selectedDurationS,screening,screeningComparisons:compareSteps(screening),
    confirmation,comparisons,passes:comparisons.every(c=>c.passes),sourceSha256,
    scope:'Research replays only. Smoothly blend zero to full sideslip feedback from rotation command time using one continuous clock through climb. The existing yaw, bank, runway, obstacle, actuator and recovery limits remain in effect.'};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({selectedDurationS,passes:report.passes}));
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
