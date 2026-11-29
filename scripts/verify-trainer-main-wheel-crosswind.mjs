import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const calmPath='docs/trainer-350w-main-wheel-clearance.json';
const outputPath='docs/trainer-350w-main-wheel-crosswind.json';
const winds=[-.10,.10];
const rotationTriggerMs=11,clearanceToleranceM=.05,observationEndS=15;
const readRepo=file=>read(path.join(repo,file));
const mainWheel=id=>id.startsWith('main-');

async function replay({runtime,files,config,reference,wind}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{assessCrosswindClimb}]=await Promise.all([
      'trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','flight-site','rigid-body','wheel-contact','crosswind-assessment'].map(load));
  const {mode,step,airStepS,schedule,level,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model=createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,
    pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,stabilizeClimbLimit:true,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.mission.planeHeightM,15);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS,takeoffCrosswindMs:wind});
  const {baseline,trace,envelope,clearanceEvent}=run;
  const windWorld=[0,wind,0];
  const airspeed=state=>Math.hypot(...airRelativeVelocityBody(state,windWorld));
  assert.equal(run.crosswindExperiment.windStartTimeS,0);
  assert.equal(run.crosswindExperiment.crosswindMs,wind);
  assert.deepEqual(baseline.environment.windWorldMs,windWorld);
  assert.equal(run.climbEnvironment,baseline.environment);
  assert.ok(trace.every(row=>row.airspeedMs===airspeed(row.state)));
  assert.deepEqual(trace[0].state.velocityWorldMs,[0,0,0]);
  const rotation=baseline.rotation,rotationEstablished=baseline.rotationEstablished;
  const atRotation=rotation?trace.find(row=>row.timeS===rotation.timeS):null;
  if(rotation)assert.ok(atRotation&&rotation.airspeedMs>=rotationTriggerMs);
  const wheelsAtRotation=atRotation?.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))??null;
  const untilRotation=rotation?.timeS??baseline.state.timeS;
  const mainUnloads=baseline.events.filter(e=>e.type==='unload'&&mainWheel(e.wheel)&&
    e.phase==='accelerate'&&e.timeBracketS[1]<=untilRotation+1e-10)
    .map(e=>({wheel:e.wheel,timeBracketS:e.timeBracketS,airspeedMs:airspeed(e.state)}));
  const bothMainStayedLoaded=!!wheelsAtRotation&&wheelsAtRotation.filter(w=>mainWheel(w.id)).every(w=>w.normalN>0)&&mainUnloads.length===0;
  const allClear=baseline.liftoff||baseline.reason==='Uncommanded liftoff before rotation.';
  const lastWheel=allClear?baseline.events.findLast(e=>e.type==='separation'&&
    e.timeBracketS[1]<=(baseline.liftoff?.timeBracketS[1]??baseline.state.timeS)+1e-9):null;
  if(lastWheel)assert.ok(wheelContactLoads(bench.gearProfile.gear,lastWheel.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  const liftoff=lastWheel?{id:lastWheel.wheel,phase:lastWheel.phase,bracketS:lastWheel.timeBracketS,
    airspeedMs:airspeed(lastWheel.state),distanceM:lastWheel.state.positionWorldM[0],
    crossTrackM:lastWheel.state.positionWorldM[1],pitchDeg:eulerFromQuaternion(lastWheel.state.orientationBodyToWorld)[1]*180/Math.PI}:null;
  const ground=trace.filter(r=>r.timeS<=(liftoff?.bracketS[1]??baseline.state.timeS)+1e-9);
  const peakGroundOffsetM=Math.max(...ground.map(r=>Math.abs(r.state.positionWorldM[1])),Math.abs(liftoff?.crossTrackM??0));
  const pathCheck=assessCrosswindClimb(run);
  const site=createFlightSite();
  const assessment=pathCheck.site.samples?pathCheck.site:
    trace.length>=2?assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok}):null;
  const geometry=prepareCollisionGeometry(envelope),obstacle=site.obstacles[0];
  const passage=assessment?.passages[0];
  const near=obstacle.minWorldM[0]-site.contactMarginM,far=obstacle.maxWorldM[0]+site.contactMarginM;
  const overhead=assessment?.samples.filter(s=>s.bounds.max[0]>=near&&s.bounds.min[0]<=far)??[];
  const finish={recordedM:clearanceEvent?.positionWorldM[0]??null,
    interpolatedM:crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(envelope,state,15).cleared),
    obstacleExitM:crossing(passage?.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>far),
    tightestSampleOverheadMarginM:overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM+obstacle.minWorldM[2])):null,
    siteStatus:assessment?.status??'incomplete',siteFailure:assessment?.failure??null,
    minimumLateralMarginM:assessment?.minimumLateralMarginM??null};
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const flightPassed=!!(baseline.ok&&run.sustained&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&assessment?.ok&&
    pathCheck.accepted&&holdS>=model.mission.clearanceHoldS-1e-8&&finish.obstacleExitM!==null);
  const rejected=baseline.rejectedAirStage??run.rejectedClimbState;
  const stopState=rejected?.state??run.state;
  const [u,v,w]=airRelativeVelocityBody(stopState,windWorld);
  const [bank,pitch,heading]=eulerFromQuaternion(stopState.orientationBodyToWorld).map(v=>v*180/Math.PI);
  const result={mode,wind,windFrom:wind>0?'left':'right',step,airStepS,schedule,level,rotation,rotationEstablished,
    wheelsAtRotation,mainUnloads,bothMainStayedLoaded,liftoff,peakGroundOffsetM,
    offsetAtRotationM:atRotation?.state.positionWorldM[1]??null,climb:run.sustained,finish,clearanceEvent,holdS,
    groundOk:baseline.ok,solverOk:run.ok,flightPassed,passes:flightPassed&&bothMainStayedLoaded,reason:run.reason,
    stop:{timeS:stopState.timeS,phase:rejected?.phase??trace.at(-1).phase,airspeedMs:airspeed(stopState),
      axialMs:u,crossTrackM:stopState.positionWorldM[1],bankDeg:bank,pitchDeg:pitch,headingDeg:heading,
      betaDeg:Math.atan2(v,Math.hypot(u,w))*180/Math.PI,reason:rejected?.reason??run.reason},
    tracking:{accepted:pathCheck.pathAccepted,settleTimeS:pathCheck.settleTimeS,final:pathCheck.final,
      peakCrossTrackM:pathCheck.peakCrossTrackM,controlsValid:pathCheck.controlsValid,
      saturationSamples:pathCheck.saturationSamples,reasons:pathCheck.reasons},
    calmReference:{recordedM:reference.finish.recordedM,interpolatedM:reference.finish.interpolatedM,liftoffMs:reference.liftoff.airspeedMs}};
  console.log(JSON.stringify(result));
  return result;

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

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the trainer span-search directory.');
  const calm=readRepo(calmPath);
  assert.ok(calm.passes&&calm.level===.10&&calm.lateRollW===122.5);
  assert.equal(calm.rotationTriggerMs,rotationTriggerMs);
  assert.equal(calm.clearanceDistanceToleranceM,clearanceToleranceM);
  assert.equal(calm.problem4Closed,false);
  for(const [file,hash] of Object.entries(calm.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const sources=new Set([...Object.keys(calm.sourceSha256),calmPath,'simulation/runtime/crosswind-assessment.js',
    'simulation/runtime/climb-crosswind.js','simulation/runtime/path-recovery.js','scripts/verify-trainer-main-wheel-crosswind.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const runs=await withTrainerRuntime('trainer-main-wheel-crosswind-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    return Promise.all(calm.runs.flatMap(reference=>winds.map(wind=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,reference,wind}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Trainer crosswind replay worker exited '+code));});
    }))));
  });
  assert.equal(runs.length,8);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.wind===a.wind);
    assert.ok(b);
    const differencesM=Object.fromEntries(['recordedM','interpolatedM','obstacleExitM'].map(key=>
      [key,a.finish[key]!==null&&b.finish[key]!==null?Math.abs(a.finish[key]-b.finish[key]):null]));
    const anyClearance=[a,b].some(r=>r.finish.recordedM!==null||r.finish.obstacleExitM!==null);
    const clearanceWithinTolerance=anyClearance?Object.values(differencesM).every(d=>d!==null&&d<=clearanceToleranceM):null;
    return {wind:a.wind,mode:a.mode,differencesM,clearanceWithinTolerance,
      sameOutcome:a.reason===b.reason&&a.finish.siteStatus===b.finish.siteStatus&&!!a.liftoff===!!b.liftoff&&
        a.bothMainStayedLoaded===b.bothMainStayedLoaded&&a.flightPassed===b.flightPassed,
      passes:a.passes&&b.passes&&clearanceWithinTolerance===true};
  });
  assert.equal(comparisons.length,4);
  const passes=comparisons.every(c=>c.passes);
  const report={schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,lateRollW:122.5,level:.10,rotationTriggerMs,
    clearanceDistanceToleranceM:clearanceToleranceM,observationEndS,problem4Closed:false,trainerValidated:false,passes,runs,comparisons,sourceSha256,
    scope:'Steady 0.10 m/s from each side from rest through climb. The runway is stationary. Assess main-wheel load, calibrated takeoff and climb, crosswind path settling, and full-aircraft obstacle clearance separately.'};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
