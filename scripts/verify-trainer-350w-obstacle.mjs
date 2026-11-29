import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath='docs/trainer-350w-centerline-verification.json';
const reportPath='docs/trainer-350w-obstacle-verification.json';
const clearanceDistanceToleranceM=.05;
const observationEndS=14;
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

// Locate the crossing within the recorded interval using the same pose
// interpolation as the swept geometry check.
function locateCrossing(before,after,interpolateSiteState,hasCrossed){
  assert.ok(!hasCrossed(before.state)&&hasCrossed(after.state));
  let lo=0,hi=1;
  for(let i=0;i<40;i++){
    const f=(lo+hi)/2;
    if(hasCrossed(interpolateSiteState(before.state,after.state,f)))hi=f;
    else lo=f;
  }
  const state=interpolateSiteState(before.state,after.state,hi);
  return {timeS:state.timeS,distanceM:state.positionWorldM[0]};
}

async function runReplay({runtime,files,previous,centerlineGuidance}){
  const imported=await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance',
    'flight-site','flight-actuators','rigid-body'].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {ACTUATOR_LIMITS},{airRelativeVelocityBody}]=imported;
  const {mode,step,schedule}=previous;
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const installation=readRepo('simulation/data/trainer-installation-v1.json');
  const model=createCalmClimb(bench,{
    powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,
    stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...installation,swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,11);
  assert.equal(model.mission.planeHeightM,15);
  // Keep recording beyond the height hold so the tail can pass the obstacle's far face.
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS:step*5,stopAfter:'clearance',observationEndS});
  const {baseline,trace,clearanceEvent,envelope}=run;
  assert.equal(baseline.ok,true);
  assert.deepEqual(baseline.rotation,previous.rotation);
  assert.deepEqual(baseline.rotationEstablished,previous.rotationEstablished);
  assert.deepEqual(baseline.liftoff.timeBracketS,previous.liftoffBracketS);
  assert.deepEqual(run.sustained,previous.sustainedClimb);
  const matched=trace.find(row=>row.timeS===previous.climbTerminal.timeS);
  assert.ok(matched);
  assert.deepEqual(matched.state.positionWorldM.slice(0,2),[previous.climbTerminal.distanceM,previous.climbTerminal.crossTrackM]);
  assert.equal(matched.clearance.minimumHeightM,previous.climbTerminal.lowestPointM);
  for(let i=1;i<trace.length;i++){
    const row=trace[i],prior=trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
    if(row.command.commandPhase!=='accelerate'){
      const [u,v,w]=airRelativeVelocityBody(prior.state,model.takeoff.environment.windWorldMs);
      const feedback=12*Math.atan2(v,Math.hypot(u,w));
      assert.equal(row.command.betaFeedbackRadS2,Math.max(-.35,Math.min(.35,feedback)));
      assert.equal(row.command.noseSteeringTargetRad,0);
    }
  }
  const site=createFlightSite();
  const assessment=assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const [obstacle]=site.obstacles,[passage]=assessment.passages;
  const geometry=prepareCollisionGeometry(envelope);
  const obstacleTopM=-obstacle.minWorldM[2];
  const [nearM,farM]=[obstacle.minWorldM[0]-site.contactMarginM,obstacle.maxWorldM[0]+site.contactMarginM];
  const overhead=assessment.samples.filter(s=>s.bounds.max[0]>=nearM&&s.bounds.min[0]<=farM);
  const entryIndex=assessment.samples.findIndex(s=>s.bounds.max[0]>=nearM);
  const needsSitePose=state=>checkSitePose(geometry,site,state);
  const obstacleEntry=entryIndex>0?locateCrossing(trace[entryIndex-1],trace[entryIndex],interpolateSiteState,
    state=>needsSitePose(state).bounds.max[0]>=nearM):null;
  const passIndex=passage.passed?trace.findIndex(row=>row.timeS===passage.timeBracketS[1]):-1;
  const obstaclePassage=passIndex>0?locateCrossing(trace[passIndex-1],trace[passIndex],interpolateSiteState,
    state=>needsSitePose(state).bounds.min[0]>farM):null;
  const crossingIndex=clearanceEvent?trace.findIndex(row=>row.timeS===clearanceEvent.timeBracketS[1]):-1;
  const betweenSamples=crossingIndex>0?locateCrossing(trace[crossingIndex-1],trace[crossingIndex],interpolateSiteState,
    state=>aircraftClearance(envelope,state,model.mission.planeHeightM).cleared):null;
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const sampleOverheadMarginM=overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM-obstacleTopM)):null;
  const result={mode,step,airStepS:step*5,schedule,rotation:baseline.rotation,takeoff:true,initialClimb:run.sustained,
    holdS,requiredHoldS:model.mission.clearanceHoldS,clearanceEvent,betweenSamples,fullyCalibrated:run.fullyCalibrated,
    missionOk:run.ok,missionReason:run.reason,terminalTimeS:run.state.timeS,terminalPositionWorldM:run.state.positionWorldM,
    terminalMinimumHeightM:run.clearance.minimumHeightM,siteStatus:assessment.status,siteOk:assessment.ok,
    siteFailure:assessment.failure,runwayEnd:assessment.endPassage,obstacle,obstaclePassage,obstacleEntry,
    obstacleExitBracketS:passage.timeBracketS,sampleOverheadMarginM,minimumLateralMarginM:assessment.minimumLateralMarginM,
    energyWh:run.energyWh};
  result.passed=run.ok&&run.fullyCalibrated&&run.clearance.cleared&&holdS>=model.mission.clearanceHoldS-1e-8&&
    assessment.ok&&obstaclePassage!==null;
  console.log(JSON.stringify({mode,step,schedule,passed:result.passed,reason:run.reason,siteStatus:assessment.status,
    siteFailure:assessment.failure,recordedClearanceM:clearanceEvent?.positionWorldM[0],betweenSamples,
    obstaclePassage,sampleOverheadMarginM}));
  return result;
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=readRepo(referencePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256)){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale centerline evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  assert.deepEqual(reference.feedback,{gainPerS2:12,maxYawAccelerationRadS2:.35});
  const {files}=trainerResearchInputs(directory);
  const selected=reference.runs.filter(row=>row.pilot==='nose-wheel');
  assert.equal(selected.length,8);
  assert.ok(selected.every(r=>r.initialClimb&&r.sustainedLiftoff&&!r.siteFailure));
  const centerlineGuidance={...reference.guidance,noseWheel:true};
  const runs=await withTrainerRuntime('trainer-350w-obstacle-',patches,runtime=>Promise.all(selected.map(row=>
    new Promise((resolve,reject)=>{
      const {mode,step,schedule,rotation,rotationEstablished,sustainedClimb}=row;
      const previous={mode,step,schedule,rotation,rotationEstablished,sustainedClimb,
        liftoffBracketS:row.separation.timeBracketS,climbTerminal:row.terminal};
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,previous,centerlineGuidance}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Obstacle replay worker exited '+code));});
    }))));
  const distanceDelta=(a,b)=>a==null||b==null?null:Math.abs(a-b);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    const recordedDistanceDeltaM=distanceDelta(a.clearanceEvent?.positionWorldM[0],b.clearanceEvent?.positionWorldM[0]);
    const crossingDistanceDeltaM=distanceDelta(a.betweenSamples?.distanceM,b.betweenSamples?.distanceM);
    const obstaclePassageDistanceDeltaM=distanceDelta(a.obstaclePassage?.distanceM,b.obstaclePassage?.distanceM);
    const passes=[recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM]
      .every(distance=>distance!==null&&distance<=clearanceDistanceToleranceM);
    return {mode:a.mode,schedule:a.schedule,recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM,passes};
  });
  assert.equal(comparisons.length,4);
  const passes=runs.every(run=>run.passed)&&comparisons.every(pair=>pair.passes);
  const sources=[...Object.keys(reference.sourceSha256),referencePath,'scripts/verify-trainer-350w-obstacle.mjs',
    'simulation/trainer-350w-centerline.runtime.patch'];
  const report={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,clearanceDistanceToleranceM,observationEndS,
    scope:'Calm air, both modeled wake trends. Whole-aircraft 15 m crossing and swept finite-obstacle passage are separate checks.',
    trainerValidated:false,problem4Closed:false,passes,runs,comparisons,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
