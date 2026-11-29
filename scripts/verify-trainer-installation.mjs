import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,rankingPath,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const tablePath = 'simulation/data/trainer-installation-v1.json';
const wingPath = 'simulation/data/trainer-ground-effect-v1.json';
const previousPath = 'docs/trainer-ground-effect-verification.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch'];
const modes = [
  {id:'wing-only',tailGroundEffect:false,propwash:false},
  {id:'tail',tailGroundEffect:true,propwash:false},
  {id:'propwash',tailGroundEffect:false,propwash:true},
  {id:'combined',tailGroundEffect:true,propwash:true},
  {id:'combined-350w',tailGroundEffect:true,propwash:true,powerLimitW:350},
];
const steps = [{maxSubstepS:.0005,airStepS:.0025},{maxSubstepS:.00025,airStepS:.00125}];
const limits = {liftoffTimeS:.02,relativeLiftoffDistance:.005,clearanceTimeS:.02,
  clearanceDistanceM:.05,terminalPositionM:.02,terminalRateRadS:.002};

async function run({runtime,files,mode}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {bodyToWorld} = await fly('rigid-body');
  const {wheelContactLoads} = await fly('wheel-contact');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const {tailGroundEffect,propwash,powerLimitW} = mode;
  const model = createCalmClimb(bench,{stabilizeClimbLimit:true,groundEffectTable:read(path.join(repo,wingPath)),
    installationTable:read(path.join(repo,tablePath)),installationOptions:{tailGroundEffect,propwash},
    ...(powerLimitW===undefined?{}:{powerLimitW})});
  return steps.map(integration=>{
    const run = runCalmClimb(model,{observationEndS:15,...integration});
    const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
    const saturated = run.trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
    const rateLimits = run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], prior=run.trace[i-1];
      return Number.isFinite(value) && value>=limit.min && value<=limit.max &&
        (!prior || Math.abs(value-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }));
    const samples = run.trace.flatMap(row=>row.air.installation?[row.air.installation]:[]);
    const max = fn=>samples.length?Math.max(...samples.map(fn)):0;
    const liftoff = run.baseline.liftoff;
    const release = liftoff && run.baseline.events.findLast(e=>e.type==='separation' &&
      e.timeBracketS[1]<=liftoff.timeBracketS[1]+1e-8);
    let separationDistanceM = null;
    if (release) {
      const timeS = (release.timeBracketS[0]+release.timeBracketS[1])/2;
      const i = run.trace.findIndex(row=>row.timeS>=timeS);
      const [a,b] = run.trace.slice(i-1,i+1);
      separationDistanceM = a.state.positionWorldM[0]+(b.state.positionWorldM[0]-a.state.positionWorldM[0])*
        (timeS-a.timeS)/(b.timeS-a.timeS);
    }
    const terminalLoad = run.ok ? null : failedStateLoads(run);
    const result = {
      accepted:run.ok && run.fullyCalibrated && site.ok && !saturated && rateLimits && run.state.timeS>=15-1e-8,
      reason:run.reason,site:site.status,fullyCalibrated:run.fullyCalibrated,siteFailure:site.failure,saturated,rateLimits,integration,
      rollingCoefficient:bench.gearProfile.targets.rollingCoefficient,powerLimitW:model.takeoff.propulsion.powerLimitW,
      liftoffTimeS:liftoff?.timeBracketS[1]??null,liftoffDistanceM:liftoff?.positionWorldM[0]??null,separationDistanceM,
      clearanceTimeS:run.clearanceEvent?.timeBracketS[1]??null,clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
      energyAtEndWh:run.energyWh,terminal:run.state,terminalLoad,
      lastRecorded:{timeS:run.trace.at(-1).timeS,pitchDeg:run.trace.at(-1).pitchDeg,
        airspeedMs:run.trace.at(-1).airspeedMs,phase:run.trace.at(-1).phase,
        alphaDeg:run.trace.at(-1).air.conditions?.alphaDeg??null},
      peakFreeAirTailInterferencePitchNm:max(s=>Math.abs(s.tailInterferencePitchNm)),
      peakTailPitchNm:max(s=>Math.abs(s.tailGroundEffectPitchNm)),
      peakPropwashPitchNm:max(s=>Math.abs(s.propwashPitchNm)),
      peakPropwashAxialIncreaseMs:max(s=>s.propwashMaxAxialIncreaseMs),
      peakTailDownwashReliefMs:tailGroundEffect?max(s=>s.freeDownwashMs-s.nearDownwashMs):0,
      peakAffectedAreaM2:Object.fromEntries(['wing','horizontalTail','verticalTail']
        .map(key=>[key,max(s=>s.propwashAffectedAreaM2[key])])),
      atLiftoff:liftoff?run.trace.find(row=>row.timeS===liftoff.timeBracketS[1])?.air.installation??null:null,
    };
    console.log(JSON.stringify({mode:mode.id,step:integration.airStepS,accepted:result.accepted,
      reason:result.reason,clearance:result.clearanceDistanceM,site:result.site,saturated,peakTail:result.peakTailPitchNm,
      peakWake:result.peakPropwashPitchNm}));
    return result;
  });

  function failedStateLoads(run) {
    try {
      const t = model.takeoff;
      const air = calibratedAirLoads(bench.air,run.state,t.environment,run.actuators);
      const prop = propulsionLoads(t.propulsion,run.state,t.environment,run.actuators.throttle);
      const contact = wheelContactLoads(bench.gearProfile.gear,run.state);
      const stateUpN = -bodyToWorld(run.state.orientationBodyToWorld,
        air.forceBodyN.map((a,i)=>a+prop.forceBodyN[i]))[2];
      const weightN = bench.body.massKg*bench.gravityMs2;
      return {timeS:run.state.timeS,airspeedMs:air.airspeedMs,upwardAirAndPropulsionN:stateUpN,weightN,
        netUpWithNoWheelReactionN:stateUpN-weightN,calibrationWeight:air.calibrationWeight,
        calibrationReason:air.calibrationReason,controls:run.actuators,
        wheels:contact.contacts.map(c=>({id:c.id,gapM:c.gapM,normalN:c.normalN}))};
    } catch (error) {
      return {error:error.message};
    }
  }
}

function compare([a,b]) {
  const difference = (x,y)=>x===null || y===null?null:Math.abs(x-y);
  const vector = (x,y)=>Math.max(...x.map((v,i)=>Math.abs(v-y[i])));
  const values = {
    liftoffTimeS:difference(a.liftoffTimeS,b.liftoffTimeS),
    relativeLiftoffDistance:b.liftoffDistanceM && a.liftoffDistanceM?
      Math.abs(a.liftoffDistanceM-b.liftoffDistanceM)/b.liftoffDistanceM:null,
    clearanceTimeS:difference(a.clearanceTimeS,b.clearanceTimeS),
    clearanceDistanceM:difference(a.clearanceDistanceM,b.clearanceDistanceM),
    terminalPositionM:vector(a.terminal.positionWorldM,b.terminal.positionWorldM),
    terminalRateRadS:vector(a.terminal.angularVelocityBodyRadS,b.terminal.angularVelocityBodyRadS),
  };
  return {...values,classificationAgrees:a.accepted===b.accepted,
    passed:a.accepted && b.accepted && Object.entries(limits).every(([key,limit])=>Number.isFinite(values[key])&&values[key]<=limit)};
}

if (isMainThread) {
  const [directory,output=path.join(repo,'docs/trainer-installation-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Usage: node scripts/verify-trainer-installation.mjs <candidate-data-dir> [report.json]');
  const {ranking,winner,files} = trainerResearchInputs(directory);
  const table = read(path.join(repo,tablePath));
  const archived = read(path.join(repo,previousPath));
  for (const [file,digest] of Object.entries({...archived.sourceSha256,...table.sourceSha256})) {
    assert.equal(fileHash(path.join(repo,file)),digest,file);
  }
  await withTrainerRuntime('aerolab-installation-',patches,async runtime=>{
    const workers = modes.map(mode=>new Worker(new URL(import.meta.url),{workerData:{runtime,files,mode}}));
    let results;
    try {
      results = await Promise.all(workers.map(worker=>new Promise((resolve,reject)=>{
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Installation worker exited with '+code));});
      })));
    } finally {
      await Promise.all(workers.map(worker=>worker.terminate()));
    }
    const baselineMatches = results[0].every((run,i)=>{
      const reference = archived.groundEffect[i];
      return run.liftoffDistanceM===reference.liftoffDistanceM && run.clearanceDistanceM===reference.clearanceDistanceM &&
        JSON.stringify(run.terminal)===JSON.stringify(reference.state);
    });
    const cases = modes.map((mode,i)=>({...mode,runs:results[i],refinement:compare(results[i])}));
    const sameWheels = results.flat().every(run=>run.rollingCoefficient===.035);
    const passed = baselineMatches && sameWheels && cases.every(c=>c.refinement.passed);
    const sources = [...Object.keys(ranking.sourceSha256),...Object.keys(archived.sourceSha256),...Object.keys(table.sourceSha256),
      rankingPath,previousPath,wingPath,tablePath,...patches.map(file=>'simulation/'+file),
      'simulation/runtime/trainer-installation.js','scripts/verify-trainer-installation.mjs','tests/trainer-installation.test.mjs'];
    const report = {schemaVersion:1,version:table.version,trainer:winner.id,measuredValidation:false,passed,
      baselineMatches,sameWheels,limits,cases,aerodynamicDataSha256:winner.coefficientsSha256,
      sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
    writeFileSync(output,JSON.stringify(report,null,2)+'\n');
    console.log(JSON.stringify({passed,baselineMatches,sameWheels,refinements:cases.map(c=>[c.id,c.refinement])}));
    if (!passed) process.exitCode=1;
  });
} else parentPort.postMessage(await run(workerData));
