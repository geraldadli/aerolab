import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,rankingPath,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const tablePath = 'simulation/data/trainer-ground-effect-v1.json';
const groundPatch = 'trainer-ground-effect.runtime.patch';
const steps = [{maxSubstepS:.0005,airStepS:.0025},{maxSubstepS:.00025,airStepS:.00125}];
const limits = {liftoffTimeS:.02,relativeLiftoffDistance:.005,clearanceTimeS:.02,
  clearanceDistanceM:.05,terminalPositionM:.02,terminalRateRadS:.002};
const endS = 15;

function separationDistance(run) {
  const liftoff = run.baseline.liftoff;
  const release = liftoff && run.baseline.events.findLast(event=>event.type==='separation' &&
    event.timeBracketS[1]<=liftoff.timeBracketS[1]+1e-8);
  if (!release) return null;
  const t = (release.timeBracketS[0]+release.timeBracketS[1])/2;
  const i = run.trace.findIndex(row=>row.timeS>=t);
  const [before,after] = run.trace.slice(i-1,i+1);
  return before.state.positionWorldM[0]+(after.state.positionWorldM[0]-before.state.positionWorldM[0])*
    (t-before.timeS)/(after.timeS-before.timeS);
}

async function evaluate({runtime,files,enabled}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const model = createCalmClimb(bench,{stabilizeClimbLimit:true,
    ...(enabled?{groundEffectTable:read(path.join(repo,tablePath))}:{})});
  const site = createFlightSite();

  return steps.map(integration=>{
    const run = runCalmClimb(model,{observationEndS:endS,...integration});
    const assessment = assessFlightSite(run.envelope,site,run.trace,{sourceRunOk:run.ok});
    const errors = new Set();
    for (const [i,row] of run.trace.entries()) {
      const prior = run.trace[i-1];
      if (Object.values(row.actuatorStatus?.saturated??{}).some(Boolean)) errors.add('Control request saturated.');
      for (const [axis,limit] of Object.entries(ACTUATOR_LIMITS)) {
        const value = row.actuators[axis];
        if (!Number.isFinite(value) || value<limit.min || value>limit.max ||
            (prior && Math.abs(value-prior.actuators[axis])>limit.rate*(row.timeS-prior.timeS)+1e-8)) {
          errors.add('Actuator position or rate exceeded.');
        }
      }
      if (row.contacts?.some(c=>c.normalN<0||c.frictionPowerW>1e-10)) errors.add('Wheel loads or friction invalid.');
      if (row.phase!=='accelerate' && row.air.calibrationWeight!==1) errors.add('Airflow left full calibration.');
    }
    const liftoff = run.baseline.liftoff;
    const firstLift = liftoff && run.trace.find(row=>row.timeS===liftoff.timeBracketS[1]);
    const samples = run.trace.filter(row=>row.air.groundEffect);
    const phases = [...new Set(samples.map(row=>row.phase))];
    const endOfInfluence = samples.at(-1);
    const effectConsistent = enabled ?
      phases.includes('accelerate') && phases.includes('rotate') && phases.includes('climb') &&
        Boolean(firstLift?.air.groundEffect) && endOfInfluence.timeS<run.state.timeS :
      samples.length===0;
    const result = {
      accepted:run.ok && run.fullyCalibrated && assessment.ok && !errors.size && effectConsistent &&
        run.state.timeS>=endS-1e-8, reason:run.reason, errors:[...errors], effectConsistent, integration,
      rollingCoefficient:bench.gearProfile.targets.rollingCoefficient,
      rotationTimeS:run.baseline.rotation?.timeS??null,
      liftoffTimeS:liftoff?.timeBracketS[1]??null,liftoffDistanceM:liftoff?.positionWorldM[0]??null,
      separationDistanceEstimateM:separationDistance(run),
      liftAtLiftoff:firstLift?.air.groundEffect??null,
      clearanceTimeS:run.clearanceEvent?.timeBracketS[1]??null,
      clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
      energyWh:run.energyWh, state:run.state, site:{status:assessment.status,failure:assessment.failure},
      groundEffect:{phases,lastSampleTimeS:endOfInfluence?.timeS??null,
        peakLiftIncreaseN:samples.length?Math.max(...samples.map(r=>r.air.groundEffect.liftDeltaN)):null,
        peakDragReductionN:samples.length?Math.max(...samples.map(r=>-r.air.groundEffect.dragDeltaN)):null},
    };
    console.log(JSON.stringify({enabled,accepted:result.accepted,maxSubstepS:integration.maxSubstepS,
      reason:result.reason,errors:result.errors,site:result.site.status,liftoff:result.liftoffDistanceM,
      clearance:result.clearanceDistanceM}));
    return result;
  });
}

function compare([a,b]) {
  const event = (left,right)=>left===null||right===null?null:Math.abs(left-right);
  const maximum = (left,right)=>Math.max(...left.map((x,i)=>Math.abs(x-right[i])));
  const differences = {
    liftoffTimeS:event(a.liftoffTimeS,b.liftoffTimeS),
    relativeLiftoffDistance:event(a.liftoffDistanceM,b.liftoffDistanceM)===null?null:
      Math.abs(a.liftoffDistanceM-b.liftoffDistanceM)/b.liftoffDistanceM,
    clearanceTimeS:event(a.clearanceTimeS,b.clearanceTimeS),
    clearanceDistanceM:event(a.clearanceDistanceM,b.clearanceDistanceM),
    terminalPositionM:maximum(a.state.positionWorldM,b.state.positionWorldM),
    terminalRateRadS:maximum(a.state.angularVelocityBodyRadS,b.state.angularVelocityBodyRadS),
  };
  return {...differences,passed:[a,b].every(run=>run.accepted) &&
    Object.entries(limits).every(([key,limit])=>Number.isFinite(differences[key])&&differences[key]<=limit)};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-ground-effect-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Usage: node scripts/verify-trainer-ground-effect.mjs <candidate-data-directory> [report.json]');
  const {ranking,winner,files} = trainerResearchInputs(directory);
  const table = read(path.join(repo,tablePath));
  assert.equal(table.candidateId,winner.id);
  for (const [file,digest] of Object.entries(table.sourceSha256)) assert.equal(fileHash(path.join(repo,file)),digest,file);

  await withTrainerRuntime('aerolab-ground-effect-',[...basePatches,groundPatch],async runtime=>{
    const workers = [false,true].map(enabled=>new Worker(new URL(import.meta.url),{workerData:{runtime,files,enabled}}));
    let cases;
    try {
      cases = await Promise.all(workers.map(worker=>new Promise((resolve,reject)=>{
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Ground-effect worker exited with '+code));});
      })));
    } finally {
      await Promise.all(workers.map(worker=>worker.terminate()));
    }
    const [freeAir,groundEffect] = cases;
    const archived = winner.cases.find(row=>row.wind===0);
    const baselineMatches = freeAir[0].liftoffDistanceM===archived.liftoffDistanceM &&
      freeAir[0].liftoffTimeS===archived.liftoffS && freeAir[0].clearanceDistanceM===archived.distanceTo15mM;
    const sameWheels = cases.flat().every(row=>row.rollingCoefficient===.035);
    const refinements = {freeAir:compare(freeAir),groundEffect:compare(groundEffect)};
    const passed = baselineMatches && sameWheels && Object.values(refinements).every(r=>r.passed);
    const sources = [...Object.keys(ranking.sourceSha256),rankingPath,tablePath,
      ...Object.keys(table.sourceSha256),'simulation/'+groundPatch,'simulation/runtime/trainer-ground-effect.js',
      'scripts/stage-trainer-research.mjs','scripts/verify-trainer-ground-effect.mjs','tests/trainer-ground-effect.test.mjs'];
    const report = {schemaVersion:1,version:table.version,trainer:winner.id,measuredValidation:false,
      limits,passed,baselineMatches,sameWheels,freeAir,groundEffect,refinements,
      aerodynamicDataSha256:winner.coefficientsSha256,
      sourceSha256:Object.fromEntries(sources.map(source=>[source,fileHash(path.join(repo,source))]))};
    writeFileSync(path.resolve(output),JSON.stringify(report,null,2)+'\n');
    console.log(JSON.stringify({passed,baselineMatches,sameWheels,refinements}));
    if (!passed) process.exitCode=1;
  });
}

if (isMainThread) await main();
else parentPort.postMessage(await evaluate(workerData));
