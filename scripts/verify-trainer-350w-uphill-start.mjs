import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

import {stageFieldConditions} from './stage-trainer-field-conditions.mjs';
import {stageUphillStart} from './stage-trainer-uphill-start.mjs';

const referencePath='docs/trainer-350w-obstacle-verification.json';
const reportPath='docs/trainer-350w-uphill-start-verification.json';
const grade=.005,observationEndS=14,clearanceDistanceToleranceM=.05;
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

async function replay({runtime,files,reference,step,centerlineGuidance}){
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{createFlightSite,assessFlightSite}]=await Promise.all(
    ['trainer-3d','calibrated-ground','calm-climb','flight-site'].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const trainer=createTrainer3D(read(files[0])),bench=createCalibratedGround(trainer,read(files[1]));
  const model=createCalmClimb(bench,{
    powerLimitW:350,lateThrottle:reference.schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,
    fieldConditions:{grade,brakeStart:true},stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:reference.mode},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,11);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS:step*5,stopAfter:'clearance',observationEndS});
  const held=run.trace.filter(row=>row.command?.brakeHeld),start=run.trace[0].state;
  assert.ok(held.length);
  for(let i=0;i<held.length;i++){
    const row=held[i],prior=run.trace[i];
    assert.equal(row,run.trace[i+1]);
    assert.deepEqual(row.state.positionWorldM,start.positionWorldM);
    assert.deepEqual(row.state.velocityWorldMs,start.velocityWorldMs);
    assert.ok(row.actuators.throttle>prior.actuators.throttle&&row.actuators.throttle-prior.actuators.throttle<=.006+1e-12);
    assert.ok(row.energyWh>prior.energyWh);
  }
  const last=held.at(-1),next=run.trace[held.length+1];
  if(next)assert.ok(next.state.positionWorldM[0]>start.positionWorldM[0]);
  const site=assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
  const result={step,airStepS:step*5,brakeHeldS:last.timeS-start.timeS,brakeReleasePowerW:last.propulsion.electricalPowerW,
    brakeReleaseThrustN:last.propulsion.thrustN,brakeHoldEnergyWh:last.energyWh,advancedAfterRelease:!!next,
    rotation:run.baseline.rotation,liftoff:run.baseline.liftoff,takeoff:run.baseline.ok,
    clearanceEvent:run.clearanceEvent,missionOk:run.ok,reason:run.reason,
    stoppedAt:{timeS:run.state.timeS,positionWorldM:run.state.positionWorldM},siteOk:site.ok,siteFailure:site.failure};
  console.log(JSON.stringify({step,brakeHeldS:result.brakeHeldS,takeoff:result.takeoff,clearance:run.clearanceEvent?.positionWorldM[0],
    missionOk:run.ok,siteOk:site.ok,reason:run.reason,stoppedAt:result.stoppedAt}));
  return result;
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const prior=readRepo(referencePath);
  for(const [file,digest] of Object.entries(prior.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  assert.ok(prior.passes&&prior.rotationTriggerMs===11&&!prior.problem4Closed);
  const reference=prior.runs.find(r=>r.mode==='advancing'&&r.schedule.startMs===6&&r.step===.0005);
  const centerlineGuidance={...readRepo('docs/trainer-350w-centerline-verification.json').guidance,noseWheel:true};
  const {files}=trainerResearchInputs(directory);
  const runs=await withTrainerRuntime('trainer-350w-uphill-',patches,async runtime=>{
    stageFieldConditions(runtime);
    stageUphillStart(runtime);
    return Promise.all([.0005,.00025].map(step=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,reference,step,centerlineGuidance}});
      worker.once('message',resolve);worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Uphill replay worker exited '+code));});
    })));
  });
  const recordedDistanceDeltaM=runs.every(r=>r.clearanceEvent)?
    Math.abs(runs[0].clearanceEvent.positionWorldM[0]-runs[1].clearanceEvent.positionWorldM[0]):null;
  const accepted=runs.every(r=>r.missionOk&&r.siteOk)&&recordedDistanceDeltaM!==null&&recordedDistanceDeltaM<=clearanceDistanceToleranceM;
  const sources=[...Object.keys(prior.sourceSha256),referencePath,'dist/flight-physics.js','scripts/stage-trainer-field-conditions.mjs',
    'scripts/stage-trainer-uphill-start.mjs','scripts/verify-trainer-350w-uphill-start.mjs'];
  const report={schemaVersion:1,grade,rotationTriggerMs:11,observationEndS,clearanceDistanceToleranceM,reference:{mode:reference.mode,schedule:reference.schedule},
    scope:'Brake holds an ideal parked pose while the power ramps. Forces, distances, height and site geometry are resolved in the tilted runway frame.',
    trainerValidated:false,problem4Closed:false,accepted,recordedDistanceDeltaM,runs,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({accepted,recordedDistanceDeltaM}));
}
if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
