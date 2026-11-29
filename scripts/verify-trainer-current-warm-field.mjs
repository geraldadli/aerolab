import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';
import {fieldAir} from './stage-trainer-field-conditions.mjs';

const archivedRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const baselinePath='docs/trainer-350w-early-rudder-steering.json';
const referencePath='docs/trainer-350w-pitch-offset-043.json';
const reportPath='docs/trainer-350w-current-warm-field.json';
const pitchBiasDeg=.043;
const field={temperatureC:27,altitudeM:450};
const readRepo=file=>read(path.join(repo,file));

async function loadArchivedReplay(expectedHash){
  const sourcePath=path.join(repo,archivedRunner);
  assert.equal(fileHash(sourcePath),expectedHash,'Pitch experiment runner changed.');
  // Preserve the recorded runner byte-for-byte and use the same staged controller and checks.
  const sourceUrl=new URL(path.basename(archivedRunner),import.meta.url);
  const source=readFileSync(sourcePath,'utf8').replace(/\r\n/g,'\n');
  const dispatch='if(isMainThread)await main();\nelse parentPort.postMessage(await replay(workerData));';
  assert.ok(source.trimEnd().endsWith(dispatch));
  const atmosphereCheck='  assert.deepEqual(ground.environment.windWorldMs,[0,wind,0]);';
  const resultBoundary='  const result={mode,wind,windFrom:';
  assert.equal(source.split(atmosphereCheck).length,2);
  assert.equal(source.split(resultBoundary).length,2);
  const asLibrary=source.trimEnd().slice(0,-dispatch.length)
    .replace(atmosphereCheck,atmosphereCheck+`
  if(config.fieldAir){
    for(const key of ['densityKgM3','dynamicViscosityPaS']){
      assert.equal(ground.environment[key],config.fieldAir[key]);
      if(run?.climbEnvironment)assert.equal(run.climbEnvironment[key],config.fieldAir[key]);
    }
  }`)
    .replace(resultBoundary,`  const lastState=(ground.rejectedAirStage??run?.rejectedClimbState)?.state??run?.state??ground.state;
  const lastAirspeedMs=pose(lastState).airspeedMs;
  const atmosphere={densityKgM3:ground.environment.densityKgM3,dynamicViscosityPaS:ground.environment.dynamicViscosityPaS};
  const stopYawRateDegS=lastState.angularVelocityBodyRadS[2]*radiansToDegrees;
  const stopRHat=lastAirspeedMs>0?lastState.angularVelocityBodyRadS[2]*bench.air.trainer.data.model.spanM/(2*lastAirspeedMs):null;
  const result={atmosphere,stopYawRateDegS,stopRHat,mode,wind,windFrom:`)
    .replace(/from '(\.\/[^']+)'/g,(_,specifier)=>`from '${new URL(specifier,sourceUrl).href}'`)
    +'export {stagePitchReplay,replay,compareSteps};';
  return import('data:text/javascript;base64,'+Buffer.from(asLibrary).toString('base64'));
}

function stageFieldAir(runtime){
  const file=path.join(runtime,'calm-takeoff.js');
  let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
  const replacements=[
    ["'groundPitchBiasDeg'].includes(key)", "'groundPitchBiasDeg','fieldAir'].includes(key)"],
    ['groundPitchBiasDeg=0}=options;', 'groundPitchBiasDeg=0,fieldAir=null}=options;'],
    ['groundEffect||installation?freeze({...CALM_ENVIRONMENT,', 'groundEffect||installation||fieldAir?freeze({...CALM_ENVIRONMENT,...fieldAir,'],
  ];
  for(const [before,after] of replacements){
    assert.equal(source.split(before).length,2,'Field air insertion point changed: '+before);
    source=source.replace(before,after);
  }
  writeFileSync(file,source);
}

async function main(){
  const [directory,output=reportPath]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const outputFile=path.resolve(repo,output);
  const archive=readRepo(referencePath),baseline=readRepo(baselinePath);
  const {groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,pitchRampMs}=archive;
  assert.deepEqual([groundRudderEnableMs,sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM],[.5,1.10,11,.05]);
  assert.deepEqual(pitchRampMs,[8.75,10.75]);
  assert.equal(archive.pitchBiasDeg,pitchBiasDeg);
  assert.equal(archive.passes,true);
  assert.equal(archive.runs.length,12);
  assert.equal(archive.problem4Closed,false);
  assert.equal(baseline.problem4Closed,false);
  assert.ok(baseline.passes);
  assert.notEqual(outputFile,path.join(repo,referencePath));
  for(const [file,hash] of Object.entries(archive.sourceSha256)){
    const sourceFile=path.join(repo,file);
    assert.notEqual(outputFile,sourceFile);
    assert.equal(fileHash(sourceFile),hash,file);
  }
  const air=fieldAir(field);
  assert.ok(air.densityKgM3<1.225&&air.dynamicViscosityPaS>1.789e-5);
  const runnerHash=archive.sourceSha256[archivedRunner];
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
  const {runs,controls}=await withTrainerRuntime('trainer-current-warm-field-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    stagePitchReplay(runtime);
    stageFieldAir(runtime);
    const nominal=cases.filter(c=>c.wind===0&&c.reference.step===.0005).map(input=>launch(input,config));
    const warmConfig={...config,fieldAir:air};
    const warm=cases.map(input=>launch(input,warmConfig));
    const [controls,runs]=await Promise.all([Promise.all(nominal),Promise.all(warm)]);
    return {runs,controls};

    function launch(input,config){
      return new Promise((resolve,reject)=>{
        const replayInput={runtime,files,config,runnerHash,pitchBiasDeg,clearanceRun:true,...input};
        const worker=new Worker(new URL(import.meta.url),{workerData:replayInput});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Warm-field replay worker exited '+code));});
      });
    }
  });
  assert.equal(controls.length,2);
  for(const control of controls){
    const reference=archive.runs.find(row=>row.mode===control.mode&&row.step===control.step&&row.wind===0);
    assert.ok(control.passes);
    for(const key of ['ground','finish','transition'])assert.deepEqual(control[key],reference[key],'Standard-air control changed.');
  }
  const comparisons=compareSteps(runs);
  assert.equal(comparisons.length,6);
  const changes=runs.map(row=>{
    const prior=archive.runs.find(p=>p.mode===row.mode&&p.wind===row.wind&&p.step===row.step);
    assert.ok(prior?.passes);
    assert.equal(prior.airStepS,row.airStepS);
    return {mode:row.mode,wind:row.wind,step:row.step,standardClearanceM:prior.finish.interpolatedM,
      warmClearanceM:row.finish.interpolatedM,standardMainLoadN:prior.ground.minMainLoadN,warmMainLoadN:row.ground.minMainLoadN,
      warmPassed:row.passes,warmReason:row.reason};
  });
  const sources=new Set([...Object.keys(archive.sourceSha256),referencePath,'scripts/stage-trainer-field-conditions.mjs',
    'dist/flight-physics.js','scripts/verify-trainer-current-warm-field.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,pitchBiasDeg,pitchRampMs,groundRudderEnableMs,
    sideslipBlendS,rotationTriggerMs,clearanceDistanceToleranceM,lateRollW:baseline.lateRollW,
    lowerToUpperWingWakeFraction:baseline.lowerToUpperWingWakeFraction,referencePath,field:{...field,...air},
    runs,controls,comparisons,changes,passes:comparisons.every(pair=>pair.passes),sourceSha256};
  writeFileSync(outputFile,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({field,comparisons,passes:report.passes}));
}

if(isMainThread)await main();
else {
  const {replay}=await loadArchivedReplay(workerData.runnerHash);
  parentPort.postMessage(await replay(workerData));
}
