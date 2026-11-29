import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

import {stageFieldConditions} from './stage-trainer-field-conditions.mjs';

const referencePath='docs/trainer-350w-field-verification.json';
const obstaclePath='docs/trainer-350w-obstacle-verification.json';
const workerPath='scripts/verify-trainer-350w-field.mjs';
const reportPath='docs/trainer-350w-warm-yaw-verification.json';
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];
const steeringTaper={enableMs:6,fullEnableMs:7,softRHat:.0045,zeroSteeringRHat:.0075};

function stageSteeringTaper(runtime){
  const file=path.join(runtime,'calm-takeoff.js');
  const source=readFileSync(file,'utf8');
  const line='      noseSteeringTargetRad=clamp(steering.headingGain*(headingTargetRad-yaw)-steering.yawDampingS*w[2],-limit,limit);';
  assert.equal(source.split(line).length,2);
  const taper=`
      if(line.steeringTaper){
        const t=line.steeringTaper;
        const measuredRHat=Math.sign(noseSteeringTargetRad)*w[2]*model.bench.air.trainer.data.model.spanM/(2*v.speed);
        const phaseIn=clamp((v.speed-t.enableMs)/(t.fullEnableMs-t.enableMs),0,1);
        const attenuation=clamp((measuredRHat-t.softRHat)/(t.zeroSteeringRHat-t.softRHat),0,1);
        // Keep corrective steering against a turn. Ease the steering that is feeding it.
        noseSteeringTargetRad*=1-phaseIn*attenuation*attenuation*(3-2*attenuation);
      }`;
  writeFileSync(file,source.replace(line,line+taper));
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=readRepo(referencePath),obstacle=readRepo(obstaclePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  const baseline=reference.runs.filter(row=>row.scenario==='warm-high');
  assert.equal(baseline.length,2);
  assert.ok(baseline.every(r=>!r.takeoff&&r.missionReason==='Calibrated rHat outside supported range.'));
  const replayInputs=obstacle.runs.filter(row=>row.mode==='advancing'&&row.schedule.startMs===6);
  const centerlineGuidance={...readRepo('docs/trainer-350w-centerline-verification.json').guidance,noseWheel:true,steeringTaper};
  const {files}=trainerResearchInputs(directory);
  const runs=await withTrainerRuntime('trainer-350w-warm-yaw-',patches,async runtime=>{
    stageFieldConditions(runtime);
    stageSteeringTaper(runtime);
    return Promise.all(replayInputs.map(previous=>new Promise((resolve,reject)=>{
      const worker=new Worker(pathToFileURL(path.join(repo,workerPath)),{workerData:{runtime,files,previous,centerlineGuidance,scenario:'warm-high'}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Warm-field replay worker exited '+code));});
    })));
  });
  assert.equal(runs.length,2);
  const [a,b]=runs;
  const heightDeltaM=a.clearanceEvent&&b.clearanceEvent?Math.abs(a.clearanceEvent.positionWorldM[0]-b.clearanceEvent.positionWorldM[0]):null;
  const betweenSamplesDeltaM=a.betweenSamples&&b.betweenSamples?Math.abs(a.betweenSamples.distanceM-b.betweenSamples.distanceM):null;
  const obstacleExitDeltaM=a.obstaclePassage&&b.obstaclePassage?Math.abs(a.obstaclePassage.distanceM-b.obstaclePassage.distanceM):null;
  const accepted=runs.every(r=>r.passed)&&[heightDeltaM,betweenSamplesDeltaM,obstacleExitDeltaM]
    .every(delta=>delta!==null&&delta<=reference.clearanceDistanceToleranceM);
  const sources=[...Object.keys(reference.sourceSha256),referencePath,'scripts/verify-trainer-350w-warm-yaw.mjs'];
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,steeringTaper,
    clearanceDistanceToleranceM:reference.clearanceDistanceToleranceM,accepted,heightDeltaM,betweenSamplesDeltaM,obstacleExitDeltaM,
    baseline:baseline.map(r=>({step:r.step,reason:r.missionReason,terminalPositionWorldM:r.terminalPositionWorldM})),runs,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({accepted,heightDeltaM,betweenSamplesDeltaM,obstacleExitDeltaM}));
}
await main();
