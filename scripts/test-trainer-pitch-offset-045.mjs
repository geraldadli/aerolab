import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const archivedRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const comparisonPaths=['docs/trainer-350w-pitch-offset-004.json','docs/trainer-350w-pitch-offset-005.json'];
const baselinePath='docs/trainer-350w-early-rudder-steering.json';
const outputPath='docs/trainer-350w-pitch-offset-045.json';
const pitchBiasDeg=.045;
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
  const archives=comparisonPaths.map(readRepo),baseline=readRepo(baselinePath);
  const {groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs}=archives[0];
  assert.deepEqual([groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM],[.5,1.10,11,.05]);
  assert.deepEqual(pitchRampMs,[8.75,10.75]);
  assert.deepEqual(archives.map(report=>report.pitchBiasDeg),[.04,.05]);
  for(const archive of archives){
    const {groundRudderEnableMs:rudder,sideslipBlendS:blend,rotationTriggerMs:trigger,clearanceDistanceToleranceM:tolerance}=archive;
    assert.deepEqual([rudder,blend,trigger,tolerance],[groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM]);
    assert.deepEqual(archive.pitchRampMs,pitchRampMs);
    assert.equal(archive.passes,true);
    assert.equal(archive.runs.length,12);
    assert.equal(archive.problem4Closed,false);
    for(const [file,hash] of Object.entries(archive.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  assert.equal(baseline.problem4Closed,false);
  assert.ok(baseline.passes);
  const runnerHash=archives[0].sourceSha256[archivedRunner];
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
  const {references,runs}=await withTrainerRuntime('trainer-pitch-offset-045-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stagePitchReplay(runtime);
    const references=[];
    for(const archive of archives){
      const reruns=await launch(archive.pitchBiasDeg,false);
      for(const row of reruns){
        const archived=archive.runs.find(p=>p.mode===row.mode&&p.wind===row.wind&&p.step===row.step);
        assert.ok(archived?.passes);
        assert.equal(archived.airStepS,row.airStepS);
        assert.deepEqual(row.ground,archived.ground,'Reference ground replay disagrees with its full-flight archive.');
      }
      references.push(...reruns);
      console.log(JSON.stringify({referenceBiasDeg:archive.pitchBiasDeg,matchedRuns:reruns.length,
        minMainLoadN:Math.min(...reruns.map(row=>row.ground.minMainLoadN))}));
    }
    return {references,runs:await launch(pitchBiasDeg,true)};

    function launch(offsetDeg,clearanceRun){
      return Promise.all(cases.map(input=>new Promise((resolve,reject)=>{
        const workerData={runtime,files,config,runnerHash,pitchBiasDeg:offsetDeg,clearanceRun,...input};
        const worker=new Worker(new URL(import.meta.url),{workerData});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Pitch replay worker exited '+code));});
      })));
    }
  });
  const comparisons=compareSteps(runs);
  assert.equal(comparisons.length,6);
  const loads=[...references,...runs].map(row=>({pitchBiasDeg:row.pitchBiasDeg,mode:row.mode,wind:row.wind,windFrom:row.windFrom,
    step:row.step,airStepS:row.airStepS,minMainLoadN:row.ground.minMainLoadN,bothMainsLoaded:row.ground.bothMainsLoaded}));
  assert.equal(loads.length,36);
  const pitchOffsetsDeg=[.04,.045,.05];
  const summarise=rows=>pitchOffsetsDeg.map(offsetDeg=>{
    const group=rows.filter(row=>row.pitchBiasDeg===offsetDeg);
    const limitingCase=group.reduce((a,b)=>(b.minMainLoadN??0)<(a.minMainLoadN??0)?b:a);
    return {pitchBiasDeg:offsetDeg,minMainLoadN:limitingCase.minMainLoadN,limitingCase,
      allMainWheelsLoaded:group.every(row=>row.bothMainsLoaded)};
  }).sort((a,b)=>Number(b.allMainWheelsLoaded)-Number(a.allMainWheelsLoaded)||(b.minMainLoadN??0)-(a.minMainLoadN??0));
  const minimumLoads={overall:summarise(loads),byStep:[...new Set(loads.map(row=>row.step))]
    .map(step=>({step,ranking:summarise(loads.filter(row=>row.step===step))}))};
  const sources=new Set([...archives.flatMap(report=>Object.keys(report.sourceSha256)),
    ...comparisonPaths,'scripts/test-trainer-pitch-offset-045.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,pitchBiasDeg,pitchRampMs,groundRudderEnableMs,
    sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,lateRollW:baseline.lateRollW,
    lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,
    pitchOffsetsDeg,referenceRuns:references,runs,comparisons,loads,minimumLoads,passes:comparisons.every(pair=>pair.passes),sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({pitchBiasDeg,minimumLoads,passes:report.passes}));
}

if(isMainThread)await main();
else {
  const {replay}=await loadArchivedReplay(workerData.runnerHash);
  parentPort.postMessage(await replay(workerData));
}
