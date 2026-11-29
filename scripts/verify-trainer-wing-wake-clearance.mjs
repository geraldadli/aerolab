import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const onsetPath='docs/trainer-350w-wing-wake-onset.json';
const outputPath='docs/trainer-350w-wing-wake-clearance.json';
const rotationTriggerMs=11;
const toleranceM=.05;
const observationEndS=14;
const levels=new Map([[6,.5],[6.5,.25]]);
const readRepo=file=>read(path.join(repo,file));

async function replay({runtime,files,config,reference}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},{eulerFromQuaternion},
    {wheelContactLoads}]=await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance',
      'flight-site','rigid-body','wheel-contact'].map(load));
  const {mode,step,airStepS,schedule,level,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model=createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',
    pitchRateTaper:true,stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.mission.planeHeightM,15);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS});
  const {baseline,trace,envelope,clearanceEvent}=run;
  assert.deepEqual(baseline.rotation,reference.rotation);
  assert.deepEqual(baseline.rotationEstablished,reference.rotationEstablished);
  assert.deepEqual(baseline.liftoff,reference.firstLiftoffTick);
  const event=baseline.events.findLast(e=>e.type==='separation'&&e.timeBracketS[1]<=baseline.liftoff.timeBracketS[1]+1e-9);
  assert.ok(event);
  assert.deepEqual({phase:event.phase,id:event.wheel,bracketS:event.timeBracketS,airspeedMs:Math.hypot(...event.state.velocityWorldMs),
    distanceM:event.state.positionWorldM[0],pitchDeg:eulerFromQuaternion(event.state.orientationBodyToWorld)[1]*180/Math.PI},
  reference.allWheelSeparation);
  assert.ok(wheelContactLoads(bench.gearProfile.gear,event.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  const rotationRow=trace.find(row=>row.timeS===baseline.rotation.timeS);
  const wheelLoadsAtRotationN=rotationRow.contacts.map(w=>w.normalN);
  assert.deepEqual(wheelLoadsAtRotationN,reference.atRotation.wheels.map(w=>w.normalN));

  const site=createFlightSite(),assessment=assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const geometry=prepareCollisionGeometry(envelope);
  const [obstacle]=site.obstacles,[passage]=assessment.passages;
  const near=obstacle.minWorldM[0]-site.contactMarginM,far=obstacle.maxWorldM[0]+site.contactMarginM;
  const overhead=assessment.samples.filter(s=>s.bounds.max[0]>=near&&s.bounds.min[0]<=far);
  const finish={recordedM:clearanceEvent?.positionWorldM[0]??null,
    interpolatedM:crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(envelope,state,15).cleared),
    obstacleExitM:crossing(passage.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>far),
    tightestSampleOverheadMarginM:overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM+obstacle.minWorldM[2])):null,
    siteStatus:assessment.status,siteFailure:assessment.failure};
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const passes=!!(baseline.ok&&run.sustained&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&
    assessment.ok&&holdS>=model.mission.clearanceHoldS-1e-8&&finish.obstacleExitM!==null);
  const result={mode,step,airStepS,schedule,level,bound,rotation:baseline.rotation,rotationEstablished:baseline.rotationEstablished,
    liftoff:reference.allWheelSeparation,wheelLoadsAtRotationN,climb:run.sustained,finish,clearanceEvent,holdS,
    clearanceHoldRequiredS:model.mission.clearanceHoldS,terminalTimeS:run.state.timeS,reason:run.reason,passes};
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
  const onset=readRepo(onsetPath);
  assert.equal(onset.rotationTriggerMs,rotationTriggerMs);
  assert.equal(onset.clearanceDistanceToleranceM,toleranceM);
  assert.equal(onset.problem4Closed,false);
  for(const [file,hash] of Object.entries(onset.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const sources=new Set([...Object.keys(onset.sourceSha256),onsetPath,'scripts/verify-trainer-wing-wake-clearance.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const references=onset.runs.filter(r=>r.level===levels.get(r.schedule.startMs));
  assert.equal(references.length,8);
  assert.equal(new Set(references.map(r=>[r.mode,r.step,r.schedule.startMs].join('/'))).size,8);
  assert.ok(references.every(r=>r.outcome==='after-established-rotation'&&r.airStepS===r.step*5));
  const runs=await withTrainerRuntime('trainer-wing-wake-clearance-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    return Promise.all(references.map(reference=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,reference}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Wake clearance replay worker exited '+code));});
    })));
  });
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    const differencesM=Object.fromEntries(['recordedM','interpolatedM','obstacleExitM'].map(key=>
      [key,a.finish[key]!==null&&b.finish[key]!==null?Math.abs(a.finish[key]-b.finish[key]):null]));
    return {mode:a.mode,schedule:a.schedule,level:a.level,differencesM,
      passes:a.passes&&b.passes&&Object.values(differencesM).every(d=>d!==null&&d<=toleranceM)};
  });
  assert.equal(comparisons.length,4);
  const passes=comparisons.every(c=>c.passes);
  const report={schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,rotationTriggerMs,clearanceDistanceToleranceM:toleranceM,
    observationEndS,problem4Closed:false,trainerValidated:false,passes,
    scope:'Strongest tested normal-rotation settings from the onset sweep. Offline calm-air replays with a full-aircraft obstacle and runway sweep.',
    runs,comparisons,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
