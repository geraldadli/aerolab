import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

import {fieldAir,fieldEnvironmentAt,runwayWeightN,stageFieldConditions} from './stage-trainer-field-conditions.mjs';

const referencePath='docs/trainer-350w-obstacle-verification.json';
const reportPath='docs/trainer-350w-field-verification.json';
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

const cases={
  baseline:{},
  'warm-high':{air:fieldAir({temperatureC:27,altitudeM:450}),temperatureC:27,altitudeM:450},
  'spatial-wind':{shear:{rightWindMs:.10,distanceScaleM:50,heightScaleM:5}},
  uphill:{grade:.005},
  downhill:{grade:-.005},
};

function checkFieldMath(){
  const nominal=fieldAir({temperatureC:15,altitudeM:0});
  assert.ok(Math.abs(nominal.densityKgM3-1.225)<.001);
  assert.ok(cases['warm-high'].air.densityKgM3<nominal.densityKgM3);
  assert.ok(cases['warm-high'].air.dynamicViscosityPaS>nominal.dynamicViscosityPaS);
  const up=runwayWeightN(22,.005),down=runwayWeightN(22,-.005);
  assert.deepEqual(up,[-down[0],0,down[2]]);
  assert.ok(up[0]<0&&Math.abs(Math.hypot(...up)-22)<1e-12);
  assert.deepEqual(runwayWeightN(22,0),[0,0,22]);
  const calm={windWorldMs:[0,0,0]},shear=cases['spatial-wind'].shear;
  const at=(x,h)=>fieldEnvironmentAt(calm,{positionWorldM:[x,0,-h]},shear);
  assert.equal(at(100,0),calm);
  const wind=at(50,5).windWorldMs[1];
  assert.ok(wind>0&&wind<at(75,5).windWorldMs[1]&&wind<at(50,10).windWorldMs[1]);
}

async function runReplay({runtime,files,previous,centerlineGuidance,scenario}){
  const imported=await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance',
    'flight-site','flight-actuators','rigid-body'].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {ACTUATOR_LIMITS},{airRelativeVelocityBody}]=imported;
  const {mode,step,schedule}=previous;
  const fieldConditions=cases[scenario];
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const installation=readRepo('simulation/data/trainer-installation-v1.json');
  const model=createCalmClimb(bench,{
    powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,fieldConditions,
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
  if(scenario==='baseline'){
    assert.equal(baseline.ok,true);
    assert.deepEqual(baseline.rotation,previous.rotation);
    assert.deepEqual(run.sustained,previous.initialClimb);
    assert.deepEqual(clearanceEvent,previous.clearanceEvent);
    assert.deepEqual(run.state.positionWorldM,previous.terminalPositionWorldM);
  }
  for(let i=1;i<trace.length;i++){
    const row=trace[i],prior=trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
    if(row.command.commandPhase!=='accelerate'){
      const [u,v,w]=airRelativeVelocityBody(prior.state,fieldEnvironmentAt(model.takeoff.environment,prior.state,fieldConditions.shear).windWorldMs);
      const feedback=12*Math.atan2(v,Math.hypot(u,w));
      assert.equal(row.command.betaFeedbackRadS2,Math.max(-.35,Math.min(.35,feedback)));
      assert.equal(row.command.noseSteeringTargetRad,0);
    }
  }
  const site=createFlightSite();
  // A rejected first solver step supplies only the parked pose.
  const initialPose=checkSitePose(prepareCollisionGeometry(envelope),site,trace[0].state);
  const assessment=trace.length>1?assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok}):
    {ok:false,status:'incomplete',samples:[initialPose],passages:[{passed:false,timeBracketS:null}],
      minimumLateralMarginM:initialPose.lateralMarginM,failure:null,endPassage:null};
  const [obstacle]=site.obstacles,[passage]=assessment.passages;
  const geometry=prepareCollisionGeometry(envelope);
  const obstacleTopM=-obstacle.minWorldM[2];
  const [nearM,farM]=[obstacle.minWorldM[0]-site.contactMarginM,obstacle.maxWorldM[0]+site.contactMarginM];
  const overhead=assessment.samples.filter(s=>s.bounds.max[0]>=nearM&&s.bounds.min[0]<=farM);
  const entryIndex=assessment.samples.findIndex(s=>s.bounds.max[0]>=nearM);
  const sitePose=state=>checkSitePose(geometry,site,state);
  const obstacleEntry=entryIndex>0?locateCrossing(trace[entryIndex-1],trace[entryIndex],interpolateSiteState,
    state=>sitePose(state).bounds.max[0]>=nearM):null;
  const passIndex=passage.passed?trace.findIndex(row=>row.timeS===passage.timeBracketS[1]):-1;
  const obstaclePassage=passIndex>0?locateCrossing(trace[passIndex-1],trace[passIndex],interpolateSiteState,
    state=>sitePose(state).bounds.min[0]>farM):null;
  const crossingIndex=clearanceEvent?trace.findIndex(row=>row.timeS===clearanceEvent.timeBracketS[1]):-1;
  const betweenSamples=crossingIndex>0?locateCrossing(trace[crossingIndex-1],trace[crossingIndex],interpolateSiteState,
    state=>aircraftClearance(envelope,state,model.mission.planeHeightM).cleared):null;
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const sampleOverheadMarginM=overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM-obstacleTopM)):null;
  const result={scenario,mode,step,airStepS:step*5,schedule,rotation:baseline.rotation,takeoff:baseline.ok,
    liftoff:baseline.liftoff,rotationEstablished:baseline.rotationEstablished,initialClimb:run.sustained,
    gravityN:model.takeoff.weightWorldN,peakAbsWindMs:Math.max(...trace.map(row=>Math.abs(fieldEnvironmentAt(model.takeoff.environment,row.state,fieldConditions.shear).windWorldMs[1]))),
    holdS,requiredHoldS:model.mission.clearanceHoldS,clearanceEvent,betweenSamples,fullyCalibrated:run.fullyCalibrated,
    missionOk:run.ok,missionReason:run.reason,terminalTimeS:run.state.timeS,terminalPositionWorldM:run.state.positionWorldM,
    terminalMinimumHeightM:run.clearance.minimumHeightM,siteStatus:assessment.status,siteOk:assessment.ok,
    siteFailure:assessment.failure,runwayEnd:assessment.endPassage,obstacle,obstaclePassage,obstacleEntry,
    obstacleExitBracketS:passage.timeBracketS,sampleOverheadMarginM,minimumLateralMarginM:assessment.minimumLateralMarginM,
    energyWh:run.energyWh};
  result.passed=run.ok&&run.fullyCalibrated&&run.clearance.cleared&&holdS>=model.mission.clearanceHoldS-1e-8&&
    assessment.ok&&obstaclePassage!==null;
  console.log(JSON.stringify({scenario,mode,step,schedule,passed:result.passed,takeoff:baseline.ok,reason:run.reason,siteStatus:assessment.status,
    siteFailure:assessment.failure,recordedClearanceM:clearanceEvent?.positionWorldM[0],betweenSamples,
    obstaclePassage,sampleOverheadMarginM}));
  return result;
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  checkFieldMath();
  const reference=readRepo(referencePath);
  const centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  for(const [file,digest] of Object.entries(reference.sourceSha256)){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale obstacle evidence: '+file);
  }
  assert.ok(reference.passes);
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  const {files}=trainerResearchInputs(directory);
  // Use the advancing-flow 105 W late-roll case, which had the smallest
  // sampled margin of the successful calm reference departures.
  const selected=reference.runs.filter(row=>row.mode==='advancing'&&row.schedule.startMs===6);
  assert.equal(selected.length,2);
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const runs=await withTrainerRuntime('trainer-350w-field-',patches,async runtime=>{
    stageFieldConditions(runtime);
    return Promise.all(Object.keys(cases).flatMap(scenario=>selected.map(previous=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,previous,centerlineGuidance,scenario}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Field verification worker exited '+code));});
    }))));
  });
  const delta=(a,b)=>a==null||b==null?null:Math.abs(a-b);
  const failureType=r=>r.missionReason?.match(/^(alphaDeg|betaDeg|pHat|qHat|rHat) /)?.[1]??r.missionReason;
  const baseline=runs.find(r=>r.scenario==='baseline'&&r.step===.0005);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.scenario===a.scenario);
    assert.ok(b);
    const recordedDistanceDeltaM=delta(a.clearanceEvent?.positionWorldM[0],b.clearanceEvent?.positionWorldM[0]);
    const crossingDistanceDeltaM=delta(a.betweenSamples?.distanceM,b.betweenSamples?.distanceM);
    const obstaclePassageDistanceDeltaM=delta(a.obstaclePassage?.distanceM,b.obstaclePassage?.distanceM);
    const outcomesAgree=a.passed===b.passed&&a.takeoff===b.takeoff&&failureType(a)===failureType(b)&&a.siteFailure?.boundary===b.siteFailure?.boundary;
    const distanceWithinTolerance=[recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM]
      .every(distance=>distance!==null&&distance<=clearanceDistanceToleranceM);
    return {scenario:a.scenario,recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM,outcomesAgree,distanceWithinTolerance,
      heightDistanceChangeM:a.clearanceEvent?a.clearanceEvent.positionWorldM[0]-baseline.clearanceEvent.positionWorldM[0]:null,accepted:a.passed&&b.passed&&distanceWithinTolerance};
  });
  assert.ok(comparisons.find(c=>c.scenario==='baseline')?.accepted,'Archived flat calm control must pass.');
  const sources=[...Object.keys(reference.sourceSha256),referencePath,'dist/flight-physics.js',
    'scripts/stage-trainer-field-conditions.mjs','scripts/verify-trainer-350w-field.mjs'];
  const report={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,clearanceDistanceToleranceM,observationEndS,cases,
    scope:'Advancing-flow nose-wheel trainer and 105 W late-roll program. Grade uses a runway-fixed frame with distance along the surface, height normal to it, and site geometry defined in that frame.',
    trainerValidated:false,problem4Closed:false,runs,comparisons,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({comparisons}));
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
