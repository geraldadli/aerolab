import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {cpSync,mkdtempSync,readFileSync,readdirSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {fileURLToPath,pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';

const repo = fileURLToPath(new URL('../',import.meta.url));
const read = file => JSON.parse(readFileSync(file,'utf8'));
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const traceHash = trace => createHash('sha256').update(JSON.stringify(trace)).digest('hex');
const identity = 'trainer-span-search-v1';
const winds = [0,-.1,.1];
const fly = (runtime,file) => import(pathToFileURL(path.join(runtime,file+'.js')).href);
const baselinePaths = ['simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json'];
const oldEvidence = ['docs/flight-climb-verification.json','docs/flight-crosswind-takeoff-verification.json'];
const firstSearch = 'docs/trainer-span-search-results.json';
const extendedSearch = 'docs/trainer-span-chord-search-results.json';
const climbLimitSources = ['simulation/trainer-climb-limit.runtime.patch','simulation/climb-limit-integration.mjs'];
const extensionIds = [205,210,215].flatMap(span=>[875,900,925].map(chord=>
  span===205&&chord===900?'span-205':`s${span}-c${chord}`));
const refinementLimits = {liftoffTimeS:.02, relativeLiftoffDistance:.005, clearanceTimeS:.02,
  clearanceDistanceM:.05, terminalPositionM:.02, terminalRateRadS:.002, obstacleTimeS:.02};

function prepare(directory,stabilizeClimbLimit) {
  const lab = mkdtempSync(path.join(directory,'solver-'));
  writeFileSync(path.join(lab,'package.json'),'{"type":"module"}\n');
  const runtime = path.join(lab,'runtime');
  cpSync(path.join(repo,'simulation/runtime'),runtime,{recursive:true});
  const patches = ['simulation/trainer-span-search.runtime.patch'];
  if (stabilizeClimbLimit) {
    patches.push(climbLimitSources[0]);
    cpSync(path.join(repo,climbLimitSources[1]),path.join(runtime,'climb-limit-integration.mjs'));
  }
  for (const file of patches) {
    const patch = spawnSync('git',['apply','--whitespace=error',path.join(repo,file)],{cwd:lab,encoding:'utf8'});
    if (patch.status!==0) throw new Error(patch.error?.message??patch.stderr);
  }
  return runtime;
}

function compareRefs(coarse,fine) {
  const difference = (a,b) => Number.isFinite(a)&&Number.isFinite(b)?Math.abs(a-b):null;
  const maxComponent = (a,b)=>Math.max(...a.map((value,i)=>Math.abs(value-b[i])));
  const d = {
    liftoffTimeS:difference(coarse.liftoffS,fine.liftoffS),
    relativeLiftoffDistance:fine.liftoffDistanceM>0&&coarse.liftoffDistanceM!==null?
      difference(coarse.liftoffDistanceM,fine.liftoffDistanceM)/fine.liftoffDistanceM:null,
    clearanceTimeS:difference(coarse.clearanceS,fine.clearanceS),
    clearanceDistanceM:difference(coarse.distanceTo15mM,fine.distanceTo15mM),
    terminalPositionM:maxComponent(coarse.end.positionWorldM,fine.end.positionWorldM),
    terminalRateRadS:maxComponent(coarse.end.angularVelocityBodyRadS,fine.end.angularVelocityBodyRadS),
    obstacleTimeS:difference(coarse.obstaclePassedS,fine.obstaclePassedS),
  };
  const classificationAgrees = coarse.accepted===fine.accepted;
  return {...d,energyTo15mWh:difference(coarse.energyTo15mWh,fine.energyTo15mWh),
    obstacleMarginM:difference(coarse.obstacleMarginM,fine.obstacleMarginM),
    classificationAgrees,passed:classificationAgrees&&Object.entries(refinementLimits)
    .every(([key,limit])=>Number.isFinite(d[key])&&d[key]<=limit)};
}

async function evaluate({runtime,directory,id,extended,stabilizeClimbLimit,previousCoefficientHashes,airfoilTrial=false,trialWind}) {
  const {createTrainer3D,lookupTrainerCoefficients} = await fly(runtime,'trainer-3d');
  const {lookupLowReCoefficients} = await fly(runtime,'calibrated-air');
  const {createCalibratedGround} = await fly(runtime,'calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly(runtime,'calm-climb');
  const {createFlightSite,assessFlightSite} = await fly(runtime,'flight-site');
  const {assessCrosswindClimb} = await fly(runtime,'crosswind-assessment');
  const {verifyTrimTrace} = await import('./verify-trim-trace.mjs');
  const original = id==='original';
  const files = original?baselinePaths.map(file=>path.join(repo,file)):
    ['high.json','low.json'].map(file=>path.join(directory,id,file));
  const [high,low] = files.map(read);
  if (!original) assert.equal(high.model.search.candidateId,id);
  const savedReference = extended&&id==='span-205' ? read(path.join(repo,firstSearch)).candidates.find(row=>row.id===id) : null;
  const coefficientsSha256 = files.map(hash);
  if (previousCoefficientHashes) {
    assert.deepEqual(coefficientsSha256,previousCoefficientHashes,`The controller comparison requires the same aerodynamic data for ${id}`);
  }
  const reusedReferenceTables = savedReference&&coefficientsSha256.every((value,i)=>value===savedReference.coefficientsSha256[i]);
  if (extended&&!original&&!reusedReferenceTables) {
    for (const data of [high,low]) {
      for (const [source,expected] of Object.entries(data.provenance.sourceSha256)) {
        assert.equal(hash(path.join(repo,source)),expected,`Stale ${id} inputs: ${source}`);
      }
    }
  }
  const bench = createCalibratedGround(createTrainer3D(high),low);
  const checks = original ? [] : ['high','low'].map(regime=>{
    const file = path.join(directory,id,regime+'-holdout.json');
    const refs = read(file);
    assert.equal(refs.length,160,`Incomplete ${regime} holdout for ${id}`);
    if (savedReference) assert.equal(hash(file),savedReference.checks.find(row=>row.regime===regime).sha256);
    const worst = Array(high.fields.length).fill(0);
    let failed = 0;
    for (const {point,coefficients} of refs) {
      const actual = regime==='high'?lookupTrainerCoefficients(bench.air.trainer,point):lookupLowReCoefficients(bench.air,point);
      const errors = actual.map((value,i)=>Math.abs(value-coefficients[i]));
      errors.forEach((error,i)=>{worst[i]=Math.max(worst[i],error);});
      if (errors.some((error,i)=>error>high.verificationGates[high.fields[i]])) failed++;
    }
    return {regime,points:refs.length,failed,worst:Object.fromEntries(high.fields.map((key,i)=>[key,worst[i]])),sha256:hash(file)};
  });
  const model = createCalmClimb(bench,stabilizeClimbLimit&&!original?{stabilizeClimbLimit:true}:{});
  const site = createFlightSite();
  const prior = original ? oldEvidence.map(file=>read(path.join(repo,file))) : null;
  function assess(wind,steps={}) {
    const options = {takeoffCrosswindMs:wind,...(!original?{observationEndS:15}:{}),...steps};
    const run = runCalmClimb(model,options);
    const priorRun = prior&&(wind===0?prior[0].runs[0]:prior[1].cases.find(entry=>entry.wind===wind).run);
    if (priorRun) assert.equal(traceHash(run.trace),traceHash(priorRun.trace),`Research adapter changed original trajectory at wind ${wind}`);
    const {baseline,trace,clearanceEvent}=run;
    const pathCheck = wind===0?null:assessCrosswindClimb(run);
    const siteCheck = pathCheck?.site ?? (trace.length>=2?assessFlightSite(run.envelope,site,trace,{sourceRunOk:run.ok}):{ok:false,status:'incomplete'});
    const saturated = trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
    const clearanceSample = clearanceEvent&&trace.find(row=>row.timeS===clearanceEvent.timeBracketS[1]);
    const obstacle = site.obstacles[0];
    const passageSamples = (siteCheck.samples??[]).filter(row=>row.bounds.max[0]>=obstacle.minWorldM[0]-site.contactMarginM&&
        row.bounds.min[0]<=obstacle.maxWorldM[0]+site.contactMarginM);
    // Vertical margin applies to the lowest aircraft point over the obstacle's
    // fore/aft extent. Site acceptance separately checks the swept envelope.
    const obstacleMarginM = passageSamples.length?Math.min(...passageSamples.map(row=>row.minimumHeightM+obstacle.minWorldM[2])):null;
    const trim = verifyTrimTrace(run);
    const minimumGroundGeometryM = Math.min(...trace.filter(row=>row.phase!=='climb').flatMap(row=>
      row.clearance.parts.filter(part=>!part.id.endsWith('-wheel')&&!part.id.endsWith('-strut')).map(part=>part.heightM)));
    const search = high.model.search;
    const filters = {
      aeroHoldout:checks.every(check=>check.failed===0),
      battery:search?.batteryPlacementOK??true,
      provisionalSpar:!search||search.assumedSparStressPa<=search.assumedSparStressLimitPa,
      model:run.ok&&baseline.diagnostics.calibratedRotation&&run.fullyCalibrated,
      groundGeometry:minimumGroundGeometryM>0,
      site:siteCheck.ok,
      controls:!saturated&&trim.valid,
      path:pathCheck?.accepted??true,
    };
    return {wind,accepted:Object.values(filters).every(Boolean),filters,
      liftoffDistanceM:baseline.liftoff?.positionWorldM[0]??null,liftoffS:baseline.liftoff?.timeBracketS[1]??null,
      distanceTo15mM:clearanceSample?.state.positionWorldM[0]??null,clearanceS:clearanceSample?.timeS??null,
      energyTo15mWh:clearanceSample?.energyWh??null,energyAtEndWh:run.energyWh,
      obstacleMarginM,minimumGroundGeometryM,obstaclePassedS:siteCheck.passages?.[0]?.timeBracketS?.[1]??null,
      siteStatus:siteCheck.status,reason:run.reason??siteCheck.failure?.message??null,
      pathReasons:pathCheck?.reasons??[],end:run.state,integration:run.integration,
      ...(airfoilTrial?{
        rotation:baseline.rotation, rotationEstablished:baseline.rotationEstablished,
        liftoffAirspeedMs:baseline.liftoff?.airspeedMs??null,
        clearance:run.clearanceEvent, finalClearance:run.clearance,
        lastSample:{timeS:run.trace.at(-1).timeS,phase:run.trace.at(-1).phase,airspeedMs:run.trace.at(-1).airspeedMs},
        envelope:run.envelope,
      }:{})};
  }
  const cases = (trialWind === undefined ? winds : [trialWind]).map(wind=>{
    const coarse = assess(wind);
    console.log(JSON.stringify({id,wind,distance:coarse.distanceTo15mM,energy:coarse.energyTo15mWh,margin:coarse.obstacleMarginM,
      accepted:coarse.accepted,reason:coarse.reason,filters:coarse.filters,pathReasons:coarse.pathReasons}));
    return coarse;
  });
  const refinement = original ? [] : cases.map(coarse=>{
    const finer = assess(coarse.wind,{maxSubstepS:.00025,airStepS:.00125});
    const comparison = compareRefs(coarse,finer);
    console.log(`${id} wind ${coarse.wind}: refinement ${comparison.passed?'passed':'unresolved or failed'}`);
    return {wind:coarse.wind,finer,comparison};
  });
  if (savedReference&&!stabilizeClimbLimit) {
    assert.equal(traceHash(cases),traceHash(savedReference.cases),'The 2.05 m / 90% reference must reproduce the original search');
    assert.equal(traceHash(refinement.map(row=>row.finer)),traceHash(savedReference.refinement.map(row=>row.finer)));
  }
  return {id,model:high.model,checks,cases,refinement,coefficientsSha256,provenance:high.provenance};
}

export { compareRefs, prepare, refinementLimits };

if (!isMainThread) {
  parentPort.postMessage(await evaluate(workerData));
} else if (process.argv[1] && path.resolve(process.argv[1])===fileURLToPath(import.meta.url)) {
  const [dataArgument,reportArgument,...flags] = process.argv.slice(2);
  const extended = flags.includes('--extended');
  const stabilizeClimbLimit = flags.includes('--stabilize-climb-limit');
  if (!dataArgument||!reportArgument||flags.some(flag=>!['--extended','--stabilize-climb-limit'].includes(flag))||
      new Set(flags).size!==flags.length||stabilizeClimbLimit&&!extended) {
    throw new Error('Usage: node scripts/run-trainer-span-search.mjs <candidate data directory> <report.json> [--extended [--stabilize-climb-limit]]');
  }
  if (extended&&path.resolve(reportArgument)===path.join(repo,firstSearch)) throw new Error('Use a new report path for the extension.');
  if (stabilizeClimbLimit&&path.resolve(reportArgument)===path.join(repo,extendedSearch)) throw new Error('Use a separate path for the controller comparison.');
  const directory = path.resolve(dataArgument);
  const previous = stabilizeClimbLimit?read(path.join(repo,extendedSearch)):null;
  if (previous) assert.deepEqual(previous.refinementLimits,refinementLimits);
  const runtime = prepare(directory,stabilizeClimbLimit);
  const ids = extended?extensionIds:['span-200','span-195','span-205'];
  const candidates = await Promise.all(['original',...ids].map(id=>new Promise((resolve,reject)=>{
    const previousCoefficientHashes = previous?.candidates.find(candidate=>candidate.id===id).coefficientsSha256;
    const worker = new Worker(new URL(import.meta.url),{workerData:{
      runtime,directory,id,extended,stabilizeClimbLimit,previousCoefficientHashes,
    }});
    worker.once('message',resolve);
    worker.once('error',reject);
    worker.once('exit',code=>{if(code!==0)reject(new Error(`${id} failed: ${code}`));});
  })));
  const scores = candidates.slice(1).map(entry=>{
    const eligible = entry.cases.every(c=>c.accepted)&&entry.refinement.every(r=>r.comparison.passed);
    return {id:entry.id,eligible,
      worstDistanceM:eligible?Math.max(...entry.cases.map(c=>c.distanceTo15mM)):null,
      meanEnergyWh:eligible?entry.cases.reduce((sum,c)=>sum+c.energyTo15mWh,0)/winds.length:null,
      minimumObstacleMarginM:eligible?Math.min(...entry.cases.map(c=>c.obstacleMarginM)):null};
  }).sort((a,b)=>(a.worstDistanceM??Infinity)-(b.worstDistanceM??Infinity)||(a.meanEnergyWh??Infinity)-(b.meanEnergyWh??Infinity));
  const sourceFiles = ['scripts/run-trainer-span-search.mjs','scripts/verify-trim-trace.mjs','simulation/trainer-span-search.runtime.patch',
    ...Object.keys(candidates[1].provenance.sourceSha256),...baselinePaths,...oldEvidence,'docs/aircraft-flight-benchmark.json',
    'dist/aircraft-data/trainer-v1.json',
    ...readdirSync(path.join(repo,'simulation/runtime')).filter(file=>file.endsWith('.js')).map(file=>'simulation/runtime/'+file)];
  if (extended) sourceFiles.push(firstSearch);
  if (stabilizeClimbLimit) sourceFiles.push(extendedSearch,...climbLimitSources);
  const report = {schemaVersion:1,id:identity,referenceCatalogueWinner:'s2.0-c0.9-p450',winds,refinementLimits,
    ...(extended?{study:'span-and-chord-extension',referenceCandidate:'span-205'}:{}),
    ...(stabilizeClimbLimit?{climbController:'trainer-climb-limit-2'}:{}),
    winner:scores.find(row=>row.eligible)?.id??null,scores,candidates,
    sourceSha256:Object.fromEntries(sourceFiles.map(file=>[file,hash(path.join(repo,file))]))};
  writeFileSync(path.resolve(reportArgument),JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({winner:report.winner,scores},null,2));
}
