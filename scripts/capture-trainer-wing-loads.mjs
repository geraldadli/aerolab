import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {cpSync,mkdtempSync,readFileSync,realpathSync,rmSync,writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';

const repo = fileURLToPath(new URL('../',import.meta.url));
const rankingFile = path.join(repo,'docs/trainer-climb-limit-ranking.json');
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const read = file => JSON.parse(readFileSync(file,'utf8'));

async function capture({runtime,files,reference,refinement}) {
  const fly = file => import(pathToFileURL(path.join(runtime,file+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model = createCalmClimb(bench,{stabilizeClimbLimit:true});
  const run = runCalmClimb(model,{takeoffCrosswindMs:reference.wind,observationEndS:15});
  assert.ok(run.ok&&refinement.comparison.passed,run.reason);
  const clearanceTime = run.clearanceEvent.timeBracketS[1];
  const clearanceSample = run.trace.find(sample=>sample.timeS===clearanceTime);
  assert.equal(clearanceSample.state.positionWorldM[0],reference.distanceTo15mM);
  const environment = run.baseline.environment;
  const airborne = run.trace.flatMap(sample=>{
    if (sample.timeS>clearanceTime || sample.air.calibrationWeight!==1 ||
        (sample.phase!=='climb' && !sample.contacts?.every(contact=>contact.gapM>0&&contact.normalN===0))) return [];
    const air = sample.phase==='climb' ? sample.air : calibratedAirLoads(bench.air,sample.state,environment,sample.actuators);
    const normal = -air.forceBodyN[2]-sample.propulsion.forceBodyN[2];
    return [{sample,air,normal}];
  });
  assert.ok(airborne.length>0);
  const {sample,air,normal} = airborne.reduce((peak,row)=>row.normal>peak.normal?row:peak);
  return {windMs:reference.wind,phase:sample.phase,timeS:sample.timeS,airspeedMs:air.airspeedMs,
    conditions:air.conditions,bodyRatesRadS:sample.state.angularVelocityBodyRadS,
    densityKgM3:environment.densityKgM3,dynamicViscosityPaS:environment.dynamicViscosityPaS,
    wholeAircraftAirNormalN:-air.forceBodyN[2],normalSpecificForceMs2:normal/bench.body.massKg,
    clearanceDistanceM:reference.distanceTo15mM,samplesConsidered:airborne.length};
}

if (!isMainThread) {
  parentPort.postMessage(await capture(workerData));
} else {
  const [dataDir,out] = process.argv.slice(2);
  if (!dataDir||!out) throw new Error('Usage: node scripts/capture-trainer-wing-loads.mjs <candidate data directory> <snapshots.json>');
  const ranking = read(rankingFile);
  assert.equal(ranking.climbController,'trainer-climb-limit-2');
  assert.equal(ranking.winner,'s215-c875');
  const winner = ranking.candidates.find(row=>row.id===ranking.winner);
  const files = ['high.json','low.json'].map(name=>path.resolve(dataDir,winner.id,name));
  assert.deepEqual(files.map(hash),winner.coefficientsSha256);
  for (const [file,digest] of Object.entries(ranking.sourceSha256)) {
    assert.equal(hash(path.join(repo,file)),digest,file);
  }
  const tempRoot = realpathSync(tmpdir());
  const lab = mkdtempSync(path.join(tempRoot,'aerolab-wing-loads-'));
  assert.equal(path.dirname(realpathSync(lab)),tempRoot);
  try {
    const runtime = path.join(lab,'runtime');
    cpSync(path.join(repo,'simulation/runtime'),runtime,{recursive:true});
    writeFileSync(path.join(lab,'package.json'),'{"type":"module"}\n');
    cpSync(path.join(repo,'simulation/climb-limit-integration.mjs'),path.join(runtime,'climb-limit-integration.mjs'));
    for (const file of ['trainer-span-search.runtime.patch','trainer-climb-limit.runtime.patch']) {
      const result = spawnSync('git',['apply','--whitespace=error',path.join(repo,'simulation',file)],{cwd:lab,encoding:'utf8'});
      if (result.status!==0) throw new Error(result.error?.message??result.stderr);
    }
    const snapshots = await Promise.all(winner.cases.map((reference,i)=>new Promise((resolve,reject)=>{
      const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,reference,refinement:winner.refinement[i]}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error(`Wind ${reference.wind} failed: ${code}`));});
    })));
    writeFileSync(path.resolve(out),JSON.stringify({candidateId:winner.id,rankingSha256:hash(rankingFile),
      coefficientsSha256:files.map(hash),model:winner.model,snapshots},null,2)+'\n');
    console.log(JSON.stringify(snapshots,null,2));
  } finally {
    rmSync(lab,{recursive:true,force:true});
  }
}
