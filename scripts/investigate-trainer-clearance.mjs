// Offline diagnosis. Reuse the span/chord study's isolated solver and compare
// recorded clearance with a crossing between the same two accepted poses.
import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {cpSync,mkdtempSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';

const repo = fileURLToPath(new URL('../',import.meta.url));
const read = file => JSON.parse(readFileSync(file,'utf8'));
const digest = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const reportPath = 'docs/trainer-span-chord-search-results.json';
const patchFile = 'simulation/trainer-span-search.runtime.patch';
const candidateId = 's215-c875';
const winds = [0,-.1,.1];
const configurations = [
  {id:'original',maxSubstepS:.0005,airStepS:.0025},
  {id:'half-contact',maxSubstepS:.00025,airStepS:.0025},
  {id:'half-air',maxSubstepS:.0005,airStepS:.00125},
  {id:'half-both',maxSubstepS:.00025,airStepS:.00125},
  {id:'quarter-both',maxSubstepS:.000125,airStepS:.000625},
];

function trackCrossing(run,interpolateSiteState,aircraftClearance) {
  const t = run.clearanceEvent.timeBracketS[1];
  const index = run.trace.findIndex(row=>row.timeS===t);
  assert.ok(index>0);
  const before = run.trace[index-1];
  const after = run.trace[index];
  const plane = run.mission.planeHeightM;
  const pose = fraction=>interpolateSiteState(before.state,after.state,fraction);
  const at = fraction=>aircraftClearance(run.envelope,pose(fraction),plane);
  const lower = at(0);
  const upper = at(1);
  assert.ok(lower.marginM<0 && upper.marginM>=0,'Expected a bracketed upward crossing');
  // Ensure we are examining a single local upward crossing. The localized
  // event is on the same pose interpolation used by the swept site checker.
  let prior = lower.marginM;
  for (let i=1;i<=16;i++) {
    const margin = at(i/16).marginM;
    assert.ok(margin>prior,'Local clearance is not monotonic inside the bracket');
    prior = margin;
  }
  let lo = 0;
  let hi = 1;
  for (let i=0;i<32;i++) {
    const middle = (lo+hi)/2;
    if (at(middle).cleared) hi=middle;
    else lo=middle;
  }
  const root = pose(hi);
  const linear = pose(-lower.marginM/(upper.marginM-lower.marginM));
  const diagnosticRow = row=>({
    timeS:row.timeS,distanceM:row.state.positionWorldM[0],marginM:row.clearance.marginM,
    limitingPart:row.clearance.limitingPart,forwardSpeedMs:row.state.velocityWorldMs[0],
  });
  return {
    bracket:[diagnosticRow(before),diagnosticRow(after)],
    localized:{timeS:root.timeS,distanceM:root.positionWorldM[0],limitingPart:at(hi).limitingPart},
    linearHeightDistanceM:linear.positionWorldM[0],
  };
}

if (!isMainThread) {
  const {runtime,files,configuration} = workerData;
  const use = file=>import(pathToFileURL(path.join(runtime,file+'.js')).href);
  const [
    {createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},
    {interpolateSiteState,assessFlightSite,createFlightSite},{aircraftClearance},
  ] = await Promise.all(['trainer-3d','calibrated-ground','calm-climb','flight-site','aircraft-clearance'].map(use));
  const [high,low] = files.map(read);
  const model = createCalmClimb(createCalibratedGround(createTrainer3D(high),low));
  const {id, ...steps} = configuration;
  const rows = winds.map(wind=>{
    const run = runCalmClimb(model,{takeoffCrosswindMs:wind,observationEndS:15,...steps});
    assert.ok(run.ok,run.reason);
    const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
    assert.ok(site.ok,site.failure?.message);
    const event = trackCrossing(run,interpolateSiteState,aircraftClearance);
    const result = {wind,handoffS:run.baseline.state.timeS,handoffState:run.baseline.state,
      handoffActuators:run.baseline.actuators,end:run.state,sitePassed:true,...event};
    console.log(`${id}, wind ${wind}: recorded ${event.bracket[1].timeS.toFixed(2)} s; localized ${event.localized.distanceM.toFixed(5)} m; handoff ${result.handoffS.toFixed(2)} s`);
    return result;
  });
  parentPort.postMessage({id,steps,rows});
} else {
  const [directory,output] = process.argv.slice(2);
  if (!directory||!output) throw new Error('Usage: node scripts/investigate-trainer-clearance.mjs <search data directory> <report.json>');
  const data = path.resolve(directory);
  const previous = read(path.join(repo,reportPath));
  const limitM = previous.refinementLimits.clearanceDistanceM;
  assert.equal(limitM,.05);
  for (const [file,expected] of Object.entries(previous.sourceSha256)) {
    // This diagnosis loads the historical runtime directly, without the ranking launcher.
    if (file==='scripts/run-trainer-span-search.mjs') continue;
    assert.equal(digest(path.join(repo,file)),expected,`Source differs from the search: ${file}`);
  }
  const reference = previous.candidates.find(candidate=>candidate.id===candidateId);
  const files = ['high.json','low.json'].map(file=>path.join(data,candidateId,file));
  assert.deepEqual(files.map(digest),reference.coefficientsSha256);
  const lab = mkdtempSync(path.join(data,'clearance-diagnosis-'));
  writeFileSync(path.join(lab,'package.json'),'{"type":"module"}\n');
  const runtime = path.join(lab,'runtime');
  cpSync(path.join(repo,'simulation/runtime'),runtime,{recursive:true});
  const patch = spawnSync('git',['apply','--whitespace=error',path.join(repo,patchFile)],{cwd:lab,encoding:'utf8'});
  if (patch.status!==0) throw new Error(patch.error?.message??patch.stderr);
  const experiments = await Promise.all(configurations.map(configuration=>new Promise((resolve,reject)=>{
    const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,configuration}});
    worker.once('message',resolve);
    worker.once('error',reject);
    worker.once('exit',code=>{if(code!==0)reject(new Error(`${configuration.id} failed: ${code}`));});
  })));
  const find = id=>experiments.find(row=>row.id===id);
  const differences = winds.map((wind,i)=>{
    const original = find('original').rows[i];
    const halfBoth = find('half-both').rows[i];
    const quarterBoth = find('quarter-both').rows[i];
    for (const [row,old] of [[original,reference.cases[i]],[halfBoth,reference.refinement[i].finer]]) {
      assert.equal(row.bracket[1].timeS,old.clearanceS);
      assert.equal(row.bracket[1].distanceM,old.distanceTo15mM);
    }
    const recordedM = Math.abs(original.bracket[1].distanceM-halfBoth.bracket[1].distanceM);
    const localizedM = Math.abs(original.localized.distanceM-halfBoth.localized.distanceM);
    return {wind,recordedM,localizedM,
      halfContactOnlyM:find('half-contact').rows[i].localized.distanceM-original.localized.distanceM,
      halfAirOnlyM:find('half-air').rows[i].localized.distanceM-original.localized.distanceM,
      halfToQuarterLocalizedM:Math.abs(halfBoth.localized.distanceM-quarterBoth.localized.distanceM),
      recordedPasses:recordedM<=limitM,localizedPasses:localizedM<=limitM};
  });
  const outputData = {schemaVersion:1,candidateId,limitM,searchReportSha256:digest(path.join(repo,reportPath)),
    coefficientSha256:files.map(digest),diagnosticSourceSha256:digest(fileURLToPath(import.meta.url)),experiments,differences};
  writeFileSync(path.resolve(output),JSON.stringify(outputData,null,2)+'\n');
  console.log(JSON.stringify(differences,null,2));
}
