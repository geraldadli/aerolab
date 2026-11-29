import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const archivedRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const pitchArchive='docs/trainer-350w-rotation-wheel-load-pitch.json';
const baselinePath='docs/trainer-350w-early-rudder-steering.json';
const outputPath='docs/trainer-350w-pitch-offset-005.json';
const pitchBiasDeg=.05;
const readRepo=file=>read(path.join(repo,file));

async function loadArchivedReplay(expectedHash){
  const sourcePath=path.join(repo,archivedRunner);
  assert.equal(fileHash(sourcePath),expectedHash,'Pitch experiment runner changed.');
  // Preserve the recorded runner byte-for-byte and use the same staged controller and checks.
  const sourceUrl=new URL(path.basename(archivedRunner),import.meta.url);
  const source=readFileSync(sourcePath,'utf8').replace(/\r\n/g,'\n');
  const dispatch='if(isMainThread)await main();\nelse parentPort.postMessage(await replay(workerData));';
  assert.ok(source.trimEnd().endsWith(dispatch));
  const asLibrary=source.trimEnd().slice(0,-dispatch.length)
    .replace(/from '(\.\/[^']+)'/g,(_,specifier)=>`from '${new URL(specifier,sourceUrl).href}'`)
    +'export {stagePitchReplay,replay,compareSteps};';
  return import('data:text/javascript;base64,'+Buffer.from(asLibrary).toString('base64'));
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const prior=readRepo(pitchArchive),baseline=readRepo(baselinePath);
  const {groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs}=prior;
  assert.deepEqual([groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM],[.5,1.10,11,.05]);
  assert.deepEqual(pitchRampMs,[8.75,10.75]);
  assert.equal(prior.selectedPitchBiasDeg,.10);
  assert.equal(prior.problem4Closed,false);
  assert.equal(baseline.problem4Closed,false);
  assert.ok(baseline.passes);
  for(const [file,hash] of Object.entries(prior.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const runnerHash=prior.sourceSha256[archivedRunner];
  assert.ok(runnerHash);
  const {stagePitchReplay,compareSteps}=await loadArchivedReplay(runnerHash);
  const {files}=trainerResearchInputs(directory);
  const calm=readRepo('docs/trainer-350w-main-wheel-clearance.json');
  const bench=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:bench.benchPower.blend,forward:forward.data.maps}};
  const cases=calm.runs.flatMap(reference=>[0,.10,-.10].map(wind=>{
    const archived=baseline.confirmation.find(row=>row.mode===reference.mode&&row.step===reference.step&&row.wind===wind);
    assert.ok(archived);
    return {reference,wind,archived};
  }));
  assert.equal(cases.length,12);
  const runs=await withTrainerRuntime('trainer-pitch-offset-005-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stagePitchReplay(runtime);
    return Promise.all(cases.map(input=>new Promise((resolve,reject)=>{
      const workerData={runtime,files,config,runnerHash,pitchBiasDeg,clearanceRun:true,...input};
      const worker=new Worker(new URL(import.meta.url),{workerData});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Pitch replay worker exited '+code));});
    })));
  });
  const comparisons=compareSteps(runs);
  assert.equal(comparisons.length,6);
  const loads=runs.map(row=>{
    const tenth=prior.confirmation.find(p=>p.mode===row.mode&&p.wind===row.wind&&p.step===row.step);
    assert.ok(tenth);
    const currentN=row.ground.minMainLoadN,baselineN=row.archived.minMainLoadN;
    return {mode:row.mode,wind:row.wind,step:row.step,currentN,baselineN,offsetPointOneN:tenth.ground.minMainLoadN,
      deltaFromBaselineN:currentN===null?null:currentN-baselineN};
  });
  const min=(key)=>Math.min(...loads.map(row=>row[key]??0));
  const worstLoadsN={offsetPointZeroFive:min('currentN'),baseline:min('baselineN'),offsetPointOne:min('offsetPointOneN')};
  const sources=new Set([...Object.keys(prior.sourceSha256),pitchArchive,'scripts/test-trainer-pitch-offset-005.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,pitchBiasDeg,pitchRampMs,groundRudderEnableMs,
    sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,lateRollW:baseline.lateRollW,
    lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,
    runs,comparisons,loads,worstLoadsN,passes:comparisons.every(pair=>pair.passes),sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({pitchBiasDeg,worstLoadsN,passes:report.passes}));
}

if(isMainThread)await main();
else {
  const {replay}=await loadArchivedReplay(workerData.runnerHash);
  parentPort.postMessage(await replay(workerData));
}
