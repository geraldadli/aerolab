import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {reflectedWakeVelocity,WAKE_REDIRECTION,wingWakeDisplacement} from '../simulation/runtime/trainer-wake-redirection.js';

const originalPath = 'docs/trainer-installation-verification.json';
const refinedPath = 'docs/trainer-low-advance-wake-verification.json';
const wingPath = 'simulation/data/trainer-ground-effect-v1.json';
const tablePath = 'simulation/data/trainer-installation-v1.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch'];
const modes = ['wing','runway','both'];

function checkBoundaries() {
  const diameterM = .127;
  const travel = (WAKE_REDIRECTION.wingSurveyXOverDiameter-WAKE_REDIRECTION.wingLeadingEdgeXOverDiameter)*diameterM;
  const atSurvey = [.25,.4,.6].map(advanceRatio=>
    wingWakeDisplacement({advanceRatio,diameterM,distancePastLeadingEdgeM:travel})/(diameterM/2));
  assert.ok([.18,.16,.055].every((expected,i)=>Math.abs(atSurvey[i]-expected)<1e-12));
  assert.equal(wingWakeDisplacement({advanceRatio:.25,diameterM,distancePastLeadingEdgeM:-.03}),0);
  assert.deepEqual(reflectedWakeVelocity(3,0,5,null),[3,0,0]);
  const down = [.2,0,Math.sqrt(1-.2**2)];
  const wall = reflectedWakeVelocity(3,3,5,down);
  assert.ok(Math.abs(wall[0]*down[0]+wall[2]*down[2])<1e-12);
  const [parallel] = reflectedWakeVelocity(3,2,5,[0,0,1]);
  assert.ok(Math.abs(parallel*(5+parallel)-3*(5+3)-2*(5+2))<1e-12);
  return {wingSurveyHalfShiftOverRadius:atSurvey,unaffectedUpstream:true,
    noBoundaryContributionWithoutOverlap:true,wallNormalVelocityZero:true,parallelExcessMomentumConserved:true};
}

async function runCases({runtime,files,id,old,prior}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const {bodyToWorld} = await fly('rigid-body');
  const {wheelContactLoads} = await fly('wheel-contact');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const weight = bench.body.massKg*bench.gravityMs2;
  const settings = {stabilizeClimbLimit:true,powerLimitW:old.powerLimitW,
    groundEffectTable:read(path.join(repo,wingPath)),installationTable:read(path.join(repo,tablePath))};
  const install = {tailGroundEffect:id!=='propwash',propwash:true};
  const original = createCalmClimb(bench,{...settings,installationOptions:install});
  const frozen = old.terminal, controls = old.terminalLoad.controls;
  const reference = externalLoads(original,frozen,controls);
  assert.ok(Math.abs(reference.netUpN-prior.previousAtSameState.netUpWithoutWheelsN)<1e-9);
  const results = {};

  for (const mode of modes) {
    const model = createCalmClimb(bench,{...settings,installationOptions:{...install,wakeRedirection:mode}});
    assert.equal(model.takeoff.controller.rotationSpeedMs,11);
    const run = runCalmClimb(model,{observationEndS:15,...old.integration});
    const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
    const saturated = run.trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
    const ratesOk = run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], previous = run.trace[i-1];
      return Number.isFinite(value)&&value>=limit.min&&value<=limit.max&&
        (!previous||Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
    }));
    const oldStateLoads = externalLoads(model,frozen,controls);
    const terminal = externalLoads(model,run.state,run.actuators);
    const {rotation,liftoff,events} = run.baseline;
    const contacts = wheelContactLoads(bench.gearProfile.gear,run.state).contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}));
    const sample = {accepted:run.ok&&run.fullyCalibrated&&site.ok&&!saturated&&ratesOk&&run.state.timeS>=15-1e-8,
      classifiedEarly:run.reason==='Uncommanded liftoff before rotation.',reason:run.reason,site:site.status,saturated,ratesOk,
      rotation,liftoff,clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
      wheelSeparation:events.filter(event=>event.type==='separation').slice(-3),
      terminal:{timeS:run.state.timeS,xM:run.state.positionWorldM[0],elevatorDeg:run.actuators.elevatorDeg,contacts,...terminal},
      atIdenticalState:{...oldStateLoads,deltaUpN:oldStateLoads.netUpN-reference.netUpN,
        deltaPitchNm:oldStateLoads.pitchNm-reference.pitchNm}};
    if (sample.classifiedEarly) {
      assert.equal(rotation,null);
      assert.ok(terminal.airspeedMs<11 && contacts.every(wheel=>wheel.gapM>0 && wheel.normalN===0));
    }
    results[mode] = sample;
    console.log(JSON.stringify({id,mode,step:old.integration.maxSubstepS,reason:sample.reason,
      speed:terminal.airspeedMs,deltaUpN:sample.atIdenticalState.deltaUpN,peakShift:terminal.redirection?.maximumWingShiftM,
      wall:terminal.redirection?.maximumReflectedIncreaseMs}));
  }
  return {integration:old.integration,rotationTriggerMs:11,powerLimitW:old.powerLimitW,
    refinedReference:{airspeedMs:prior.terminal.airspeedMs,reason:prior.reason,atIdenticalState:reference},modes:results};

  function externalLoads(model,state,actuators) {
    const {environment,propulsion} = model.takeoff;
    const air = calibratedAirLoads(bench.air,state,environment,actuators);
    const prop = propulsionLoads(propulsion,state,environment,actuators.throttle);
    const up = force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    const hubHeightM = -state.positionWorldM[2]-bodyToWorld(state.orientationBodyToWorld,propulsion.offsetBodyM)[2];
    const axisDown = bodyToWorld(state.orientationBodyToWorld,[1,0,0])[2];
    const radiusM = propulsion.diameterM/2;
    return {airspeedMs:air.airspeedMs,netUpN:up(air.forceBodyN)+up(prop.forceBodyN)-weight,
      pitchNm:air.momentBodyNm[1]+prop.momentBodyNm[1],thrustN:prop.thrustN,
      hubHeightOverRadius:hubHeightM/radiusM,tipClearanceM:hubHeightM-radiusM*Math.sqrt(1-axisDown**2),
      redirection:air.installation?.wakeRedirection??null};
  }
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-wake-redirection-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const original = read(path.join(repo,originalPath)), refined = read(path.join(repo,refinedPath));
  for (const [file,digest] of Object.entries({...original.sourceSha256,...refined.sourceSha256})) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale wake reference: '+file);
  }
  const {files} = trainerResearchInputs(directory);
  const boundaryChecks = checkBoundaries();
  const cases = await withTrainerRuntime('trainer-wake-redirection-',patches,async runtime=>
    Promise.all(refined.cases.map(async ({id,runs})=>{
      const reference = original.cases.find(row=>row.id===id);
      const resolutions = await Promise.all(runs.map((prior,i)=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,old:reference.runs[i],prior}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Redirection worker exited '+code)));
      })));
      const [coarse,fine] = resolutions;
      const convergence = Object.fromEntries(modes.map(mode=>{
        const a = coarse.modes[mode], b = fine.modes[mode];
        const clearanceDeltaM = a.clearanceDistanceM===null||b.clearanceDistanceM===null?null:
          Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
        return [mode,{classificationAgrees:a.reason===b.reason&&a.accepted===b.accepted,
          terminalSpeedDeltaMs:Math.abs(a.terminal.airspeedMs-b.terminal.airspeedMs),
          clearanceDeltaM,clearanceLimitM:original.limits.clearanceDistanceM,
          clearanceConverged:clearanceDeltaM===null?null:clearanceDeltaM<=original.limits.clearanceDistanceM}];
      }));
      return {id,resolutions,convergence};
    })));
  assert.equal(cases.length,3);
  const inputs = [originalPath,refinedPath,'simulation/runtime/trainer-wake-redirection.js',
    'simulation/trainer-wake-redirection.runtime.patch','scripts/verify-trainer-wake-redirection.mjs'];
  const report = {schemaVersion:1,trainerValidated:false,problem4Closed:false,model:WAKE_REDIRECTION,boundaryChecks,
    cases,sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCases(workerData));
