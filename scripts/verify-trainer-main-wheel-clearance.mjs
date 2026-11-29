import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const groundPath='docs/trainer-350w-main-wheel-load.json';
const previousPath='docs/trainer-350w-wing-wake-clearance.json';
const outputPath='docs/trainer-350w-main-wheel-clearance.json';
const level=.10,lateRollW=122.5,rotationTriggerMs=11,toleranceM=.05,observationEndS=14;
const readRepo=file=>read(path.join(repo,file));

async function replay({runtime,files,config,reference,prior}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {eulerFromQuaternion},{wheelContactLoads}]=await Promise.all([
      'trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','flight-site','rigid-body','wheel-contact'].map(load));
  const {mode,step,schedule,bound}=reference;
  const airStepS=prior.airStepS;
  assert.equal(airStepS,step*5);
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
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS});
  const {baseline,trace,envelope,clearanceEvent}=run;
  assert.deepEqual(baseline.rotation,reference.rotation);
  assert.deepEqual(baseline.rotationEstablished,reference.rotationEstablished);
  const rotationRow=trace.find(row=>row.timeS===baseline.rotation.timeS);
  const wheelsAtRotation=rotationRow.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}));
  assert.deepEqual(wheelsAtRotation,reference.wheelsAtRotation);
  assert.ok(wheelsAtRotation.filter(w=>w.id.startsWith('main-')).every(w=>w.normalN>0));
  const mainUnloadBeforeCommand=baseline.events.filter(e=>e.type==='unload'&&e.wheel.startsWith('main-')&&
    e.phase==='accelerate'&&e.timeBracketS[1]<=baseline.rotation.timeS+1e-10);
  assert.deepEqual(mainUnloadBeforeCommand,reference.mainUnloadBeforeCommand);
  assert.equal(mainUnloadBeforeCommand.length,0);
  const last=baseline.events.findLast(e=>e.type==='separation'&&e.timeBracketS[1]<=baseline.liftoff.timeBracketS[1]+1e-9);
  assert.ok(last&&wheelContactLoads(bench.gearProfile.gear,last.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  const liftoff={phase:last.phase,id:last.wheel,bracketS:last.timeBracketS,airspeedMs:Math.hypot(...last.state.velocityWorldMs),
    distanceM:last.state.positionWorldM[0],pitchDeg:eulerFromQuaternion(last.state.orientationBodyToWorld)[1]*180/Math.PI};
  assert.deepEqual(liftoff,reference.allWheelSeparation);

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
  const passes=!!(baseline.ok&&run.sustained&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&assessment.ok&&
    holdS>=model.mission.clearanceHoldS-1e-8&&finish.obstacleExitM!==null);
  const result={mode,step,airStepS,schedule,level,bound,rotation:baseline.rotation,rotationEstablished:baseline.rotationEstablished,
    wheelsAtRotation,mainUnloadBeforeCommand,liftoff,climb:run.sustained,finish,clearanceEvent,holdS,
    clearanceHoldRequiredS:model.mission.clearanceHoldS,terminalTimeS:run.state.timeS,reason:run.reason,passes,
    previous25PercentRecordedM:prior.finish.recordedM};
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
  const ground=readRepo(groundPath),previous=readRepo(previousPath);
  for(const input of [ground,previous]){
    assert.equal(input.rotationTriggerMs,rotationTriggerMs);
    assert.equal(input.clearanceDistanceToleranceM,toleranceM);
    assert.equal(input.problem4Closed,false);
    for(const [file,hash] of Object.entries(input.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  const sources=new Set([...Object.keys(ground.sourceSha256),groundPath,previousPath,'scripts/verify-trainer-main-wheel-clearance.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const references=ground.runs.filter(r=>r.level===level&&r.schedule.startMs===6.5);
  assert.equal(references.length,4);
  assert.equal(new Set(references.map(r=>r.mode+'/'+r.step)).size,4);
  assert.ok(references.every(r=>r.bothMainStayedLoaded&&r.rotationEstablished&&r.allWheelSeparation));
  const runs=await withTrainerRuntime('trainer-main-wheel-clearance-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    return Promise.all(references.map(reference=>new Promise((resolve,reject)=>{
      const prior=previous.runs.find(r=>r.level===.25&&r.mode===reference.mode&&r.step===reference.step&&r.schedule.startMs===6.5);
      assert.ok(prior?.passes);
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,reference,prior}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Main-wheel clearance replay worker exited '+code));});
    })));
  });
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode);
    assert.ok(b);
    const differencesM=Object.fromEntries(['recordedM','interpolatedM','obstacleExitM'].map(key=>
      [key,a.finish[key]!==null&&b.finish[key]!==null?Math.abs(a.finish[key]-b.finish[key]):null]));
    return {mode:a.mode,differencesM,passes:a.passes&&b.passes&&Object.values(differencesM).every(d=>d!==null&&d<=toleranceM)};
  });
  assert.equal(comparisons.length,2);
  const passes=comparisons.every(c=>c.passes);
  const report={schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,lateRollW,level,rotationTriggerMs,
    clearanceDistanceToleranceM:toleranceM,observationEndS,problem4Closed:false,trainerValidated:false,passes,
    scope:'Offline calm-air runs at 10% propwash and 122.5 W late roll. Require exact ground-event reproduction and full-aircraft obstacle and runway clearance.',
    runs,comparisons,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
