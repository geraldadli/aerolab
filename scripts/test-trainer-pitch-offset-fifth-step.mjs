import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const archivedRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const baselinePath='docs/trainer-350w-early-rudder-steering.json';
const referencePath='docs/trainer-350w-pitch-offset-fourth-step.json';
const outputPath='docs/trainer-350w-pitch-offset-fifth-step.json';
const pitchOffsetsDeg=[.042875,.043];
const readRepo=file=>read(path.join(repo,file));

async function loadArchivedReplay(expectedHash){
  const sourcePath=path.join(repo,archivedRunner);
  assert.equal(fileHash(sourcePath),expectedHash,'Pitch experiment runner changed.');
  // Preserve the recorded runner byte-for-byte and use the same staged controller and checks.
  const sourceUrl=new URL(path.basename(archivedRunner),import.meta.url);
  const source=readFileSync(sourcePath,'utf8').replace(/\r\n/g,'\n');
  const dispatch='if(isMainThread)await main();\nelse parentPort.postMessage(await replay(workerData));';
  assert.ok(source.trimEnd().endsWith(dispatch));
  const takeoffCall='runCalmTakeoff(model.takeoff,{...settings,maxTimeS:5})';
  assert.equal(source.split(takeoffCall).length,2);
  // Rotation loads are recorded before this checkpoint. Stop once rotation is established.
  const asLibrary=source.trimEnd().slice(0,-dispatch.length)
    .replace(takeoffCall,"runCalmTakeoff(model.takeoff,{...settings,maxTimeS:5,stopAfter:'rotation'})")
    .replace(/from '(\.\/[^']+)'/g,(_,specifier)=>`from '${new URL(specifier,sourceUrl).href}'`)
    +'export {stagePitchReplay,replay};';
  return import('data:text/javascript;base64,'+Buffer.from(asLibrary).toString('base64'));
}

async function main(){
  const [directory,output=outputPath]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const archive=readRepo(referencePath),baseline=readRepo(baselinePath);
  const {groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs}=archive;
  const outputFile=path.resolve(repo,output);
  assert.notEqual(outputFile,path.join(repo,baselinePath));
  assert.notEqual(outputFile,path.join(repo,referencePath));
  assert.deepEqual([groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM],[.5,1.10,11,.05]);
  assert.deepEqual(pitchRampMs,[8.75,10.75]);
  assert.equal(archive.problem4Closed,false);
  assert.equal(archive.allMainWheelsLoaded,true);
  assert.equal(baseline.problem4Closed,false);
  assert.ok(baseline.passes);
  for(const [file,hash] of Object.entries(archive.sourceSha256)){
    const sourceFile=path.join(repo,file);
    assert.notEqual(outputFile,sourceFile);
    assert.equal(fileHash(sourceFile),hash,file);
  }
  assert.deepEqual(archive.pitchOffsetsDeg,pitchOffsetsDeg);
  assert.equal(archive.allRotationsEstablished,true);
  const {groundStepS:previousGroundStepS,airStepS}=archive;
  assert.equal(previousGroundStepS,.0000625);
  const groundStepS=previousGroundStepS/2;
  const runnerHash=archive.sourceSha256[archivedRunner];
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
  // The 0.25 ms zero-offset archive is used for diagnostic context only.
  const cases=calm.runs.filter(reference=>reference.step===.00025).flatMap(reference=>[0,.10,-.10].map(wind=>{
    const archived=baseline.confirmation.find(row=>row.mode===reference.mode&&row.step===reference.step&&row.wind===wind);
    assert.ok(archived);
    return {reference:{...reference,step:groundStepS,airStepS},wind,archived};
  }));
  assert.equal(cases.length,6);
  const runs=await withTrainerRuntime('trainer-pitch-offset-fifth-step-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stagePitchReplay(runtime);
    return Promise.all(cases.flatMap(input=>pitchOffsetsDeg.map(pitchBiasDeg=>new Promise((resolve,reject)=>{
      const replayInput={runtime,files,config,runnerHash,pitchBiasDeg,clearanceRun:false,...input};
      const worker=new Worker(new URL(import.meta.url),{workerData:replayInput});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Pitch replay worker exited '+code));});
    }))));
  });
  assert.equal(runs.length,12);
  assert.equal(new Set(runs.map(row=>[row.pitchBiasDeg,row.mode,row.wind].join('/'))).size,12);
  const loads=runs.map(row=>{
    assert.equal(row.step,groundStepS);
    assert.equal(row.airStepS,airStepS);
    const old=archive.runs.find(p=>p.pitchBiasDeg===row.pitchBiasDeg&&p.mode===row.mode&&p.wind===row.wind);
    assert.ok(old?.ground.bothMainsLoaded);
    assert.equal(old.step,previousGroundStepS);
    assert.equal(old.airStepS,airStepS);
    const {minMainLoadN,bothMainsLoaded,rotation,rotationEstablished}=row.ground;
    return {pitchBiasDeg:row.pitchBiasDeg,mode:row.mode,wind:row.wind,windFrom:row.windFrom,minMainLoadN,bothMainsLoaded,
      rotationEstablished:!!rotationEstablished,rotationCommandS:rotation?.timeS??null,
      priorMainLoadN:old.ground.minMainLoadN};
  });
  const ranking=pitchOffsetsDeg.map(pitchBiasDeg=>{
    const group=loads.filter(row=>row.pitchBiasDeg===pitchBiasDeg);
    assert.equal(group.length,6);
    const limitingCase=group.reduce((a,b)=>(b.minMainLoadN??0)<(a.minMainLoadN??0)?b:a);
    const priorMinimumN=Math.min(...group.map(row=>row.priorMainLoadN));
    return {pitchBiasDeg,minMainLoadN:limitingCase.minMainLoadN,limitingCase,priorMinimumN,
      changeFromPriorN:limitingCase.minMainLoadN===null?null:limitingCase.minMainLoadN-priorMinimumN,
      allMainWheelsLoaded:group.every(row=>row.bothMainsLoaded),allRotationsEstablished:group.every(row=>row.rotationEstablished)};
  }).sort((a,b)=>Number(b.allMainWheelsLoaded)-Number(a.allMainWheelsLoaded)||(b.minMainLoadN??0)-(a.minMainLoadN??0));
  const sources=new Set([...Object.keys(archive.sourceSha256),referencePath,'scripts/test-trainer-pitch-offset-fifth-step.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,groundRudderEnableMs,sideslipBlendS,
    rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs,pitchOffsetsDeg,groundStepS,airStepS,referencePath,
    previousGroundStepS,
    lateRollW:baseline.lateRollW,lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,
    runs,loads,ranking,allMainWheelsLoaded:loads.every(row=>row.bothMainsLoaded),
    allRotationsEstablished:loads.every(row=>row.rotationEstablished),sourceSha256,
    scope:'Replays stop at established rotation. Only the ground step is halved. Loads are measured at the rotation command.'};
  writeFileSync(outputFile,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({groundStepS,ranking,allMainWheelsLoaded:report.allMainWheelsLoaded,
    allRotationsEstablished:report.allRotationsEstablished}));
}

if(isMainThread)await main();
else {
  const {replay}=await loadArchivedReplay(workerData.runnerHash);
  parentPort.postMessage(await replay(workerData));
}
