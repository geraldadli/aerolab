import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const archivedRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const baselinePath='docs/trainer-350w-early-rudder-steering.json';
const referencePaths=['docs/trainer-350w-pitch-offset-04275.json','docs/trainer-350w-pitch-offset-043.json'];
const outputPath='docs/trainer-350w-pitch-offset-third-step.json';
const newBiasDeg=.042875,groundStepS=.000125,airStepS=.000625;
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
    +'export {stagePitchReplay,replay};';
  return import('data:text/javascript;base64,'+Buffer.from(asLibrary).toString('base64'));
}

async function main(){
  const [directory,output=outputPath]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const archives=referencePaths.map(readRepo),baseline=readRepo(baselinePath);
  const {groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs}=archives[0];
  const outputFile=path.resolve(repo,output);
  assert.notEqual(outputFile,path.join(repo,baselinePath));
  assert.deepEqual([groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM],[.5,1.10,11,.05]);
  assert.deepEqual(pitchRampMs,[8.75,10.75]);
  assert.deepEqual(archives.map(archive=>archive.pitchBiasDeg),[.04275,.043]);
  for(const [i,archive] of archives.entries()){
    assert.notEqual(outputFile,path.join(repo,referencePaths[i]));
    assert.deepEqual([archive.groundRudderEnableMs,archive.sideslipBlendS,archive.rotationTriggerMs,archive.clearanceDistanceToleranceM],
      [groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM]);
    assert.deepEqual(archive.pitchRampMs,pitchRampMs);
    assert.equal(archive.passes,true);
    assert.equal(archive.runs.length,12);
    assert.equal(archive.problem4Closed,false);
    for(const [file,hash] of Object.entries(archive.sourceSha256)){
      const sourceFile=path.join(repo,file);
      assert.notEqual(outputFile,sourceFile);
      assert.equal(fileHash(sourceFile),hash,file);
    }
  }
  assert.equal(baseline.problem4Closed,false);
  assert.ok(baseline.passes);
  const runnerHash=archives[0].sourceSha256[archivedRunner];
  assert.ok(runnerHash);
  const {stagePitchReplay}=await loadArchivedReplay(runnerHash);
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
  const finerCases=cases.filter(({reference})=>reference.step===2*groundStepS).map(input=>{
    assert.equal(input.reference.airStepS,2*airStepS);
    return {...input,reference:{...input.reference,step:groundStepS,airStepS}};
  });
  assert.equal(finerCases.length,6);
  const runs=await withTrainerRuntime('trainer-pitch-offset-third-step-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stagePitchReplay(runtime);

    // Only the new offset needs a new run at the previously tested step sizes.
    // At the finest step the new offset also continues through climb and clearance.
    const handoffCases=[
      ...cases.map(input=>({input,pitchBiasDeg:newBiasDeg})),
      ...finerCases.flatMap(input=>archives.map(archive=>({input,pitchBiasDeg:archive.pitchBiasDeg}))),
    ];
    const handoffs=[];
    for(let i=0;i<handoffCases.length;i+=12){
      const batch=handoffCases.slice(i,i+12);
      handoffs.push(...await Promise.all(batch.map(({input,pitchBiasDeg})=>launch(input,pitchBiasDeg,false))));
    }
    return [...handoffs,...await Promise.all(finerCases.map(input=>launch(input,newBiasDeg,true)))];

    function launch(input,pitchBiasDeg,clearanceRun){
      return new Promise((resolve,reject)=>{
        const replayInput={runtime,files,config,runnerHash,pitchBiasDeg,clearanceRun,...input};
        const worker=new Worker(new URL(import.meta.url),{workerData:replayInput});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Pitch replay worker exited '+code));});
      });
    }
  });
  assert.equal(runs.length,30);
  const pitchOffsetsDeg=[.04275,newBiasDeg,.043];
  const steps=[4*groundStepS,2*groundStepS,groundStepS];
  const loads=[...archives.flatMap(archive=>archive.runs.map(row=>loadRow(row,'archived'))),
    ...runs.map(row=>loadRow(row,'new'))];
  assert.equal(loads.length,54);
  assert.equal(new Set(loads.map(row=>[row.pitchBiasDeg,row.mode,row.wind,row.step].join('/'))).size,54);
  const rankingByStep=steps.map(step=>{
    const ranking=pitchOffsetsDeg.map(pitchBiasDeg=>{
      const group=loads.filter(row=>row.step===step&&row.pitchBiasDeg===pitchBiasDeg);
      assert.equal(group.length,6);
      assert.ok(group.every(row=>row.airStepS===step*5));
      const limitingCase=group.reduce((a,b)=>(b.minMainLoadN??0)<(a.minMainLoadN??0)?b:a);
      return {pitchBiasDeg,minMainLoadN:limitingCase.minMainLoadN,limitingCase,
        allMainWheelsLoaded:group.every(row=>row.bothMainsLoaded)};
    }).sort((a,b)=>Number(b.allMainWheelsLoaded)-Number(a.allMainWheelsLoaded)||(b.minMainLoadN??0)-(a.minMainLoadN??0));
    return {step,airStepS:step*5,ranking};
  });
  const sources=new Set([...archives.flatMap(archive=>Object.keys(archive.sourceSha256)),
    ...referencePaths,'scripts/test-trainer-pitch-offset-third-step.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const clearanceRuns=runs.filter(row=>row.clearanceRun);
  assert.equal(clearanceRuns.length,6);
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,groundRudderEnableMs,sideslipBlendS,
    rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs,pitchOffsetsDeg,steps,referencePaths,
    lateRollW:baseline.lateRollW,lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,
    runs,loads,rankingByStep,allMainWheelsLoaded:loads.every(row=>row.bothMainsLoaded),
    finestClearancePassed:clearanceRuns.every(row=>row.passes),sourceSha256,
    scope:'Compare main-wheel loads at the 11 m/s command. The previous zero-offset baseline at 0.25 ms ground step is diagnostic context only for the new 0.125 ms runs. The intermediate nose-up offset also runs through clearance at the finest step.'};
  writeFileSync(outputFile,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({rankingByStep,allMainWheelsLoaded:report.allMainWheelsLoaded,finestClearancePassed:report.finestClearancePassed}));

  function loadRow(row,source){
    return {pitchBiasDeg:row.pitchBiasDeg,mode:row.mode,wind:row.wind,windFrom:row.windFrom,step:row.step,airStepS:row.airStepS,
      minMainLoadN:row.ground.minMainLoadN,bothMainsLoaded:row.ground.bothMainsLoaded,source};
  }
}

if(isMainThread)await main();
else {
  const {replay}=await loadArchivedReplay(workerData.runnerHash);
  parentPort.postMessage(await replay(workerData));
}
