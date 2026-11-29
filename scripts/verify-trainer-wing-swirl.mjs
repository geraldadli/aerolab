import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {createWingSwirlField,SWIRL_EVIDENCE} from '../simulation/runtime/trainer-propwash-swirl.js';
import {axialWakeAt} from '../simulation/runtime/trainer-installation.js';
import {wakeProfileAt} from '../simulation/runtime/trainer-propwash-profile.js';

const originalPath = 'docs/trainer-installation-verification.json';
const redirectionPath = 'docs/trainer-wake-redirection-verification.json';
const wingPath = 'simulation/data/trainer-ground-effect-v1.json';
const tablePath = 'simulation/data/trainer-installation-v1.json';
const polarPath = 'simulation/data/trainer-swirl-polar-v1.json';
const generatorPath = 'simulation/generate_trainer_swirl_polar.py';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch'];

function checkField() {
  const input = {radiusM:.1524,densityKgM3:1.225,axialMs:9,axialIncrease:()=>6,shaftTorqueNm:.36,
    shaftPowerW:375,diskPowerW:262.5,spinDirection:1};
  const field = createWingSwirlField(input);
  assert.ok(Math.abs(field.transferredTorqueNm-input.shaftTorqueNm)<1e-12);
  assert.ok(field.swirlPowerW<=field.availablePowerW);
  const left = field.velocityAt(-.07,0)[2], right = field.velocityAt(.07,0)[2];
  assert.ok(left>0 && right===-left);
  const reversed = createWingSwirlField({...input,spinDirection:-1});
  assert.equal(reversed.velocityAt(.07,0)[2],left);
  assert.deepEqual(field.velocityAt(0,0),[0,0,0]);
  assert.deepEqual(field.velocityAt(.2,0),[0,0,0]);
  const limited = createWingSwirlField({...input,diskPowerW:374});
  assert.ok(limited.transferredTorqueNm<input.shaftTorqueNm && Math.abs(limited.swirlPowerW-1)<1e-12);
  return {mirroredSides:true,reversedSpin:true,zeroAtHubAndOutsideWake:true,torqueAndEnergyBounded:true};
}

function summarized(details) {
  if (!details?.strips.length) return null;
  const {strips,...totals} = details;
  return {...totals,netUpN:totals.leftUpN+totals.rightUpN,
    angleRangeDeg:[Math.min(...strips.map(s=>s.angleWithDeg)),Math.max(...strips.map(s=>s.angleWithDeg))],
    maxCrossflowMs:Math.max(...strips.map(s=>s.crossflowMs)),
    stripsOutsideOldFit:strips.filter(s=>s.angleWithDeg< -5 || s.angleWithDeg>7).length,
    stripsOutsideSectionTable:strips.filter(s=>s.outsideSectionTable).length,
    minimumSectionConfidence:totals.law==='section'?Math.min(...strips.map(s=>s.sectionConfidence)):null};
}

function staticBenchmark() {
  const diameterM = .127, radiusM = diameterM/2, rpm = 6000, densityKgM3 = 1.225;
  // UIUC static coefficients bracketing 6000 rpm, on the same DA4002 propeller.
  const mix = (rpm-5930)/(6483.333-5930);
  const ct = .125383+mix*(.128062-.125383), cp = .088644+mix*(.091539-.088644);
  const thrustN = ct*densityKgM3*(rpm/60)**2*diameterM**4;
  const shaftPowerW = cp*densityKgM3*(rpm/60)**3*diameterM**5;
  const shaftTorqueNm = shaftPowerW/(rpm*Math.PI/30);
  const distanceM = 2*diameterM, axialMs = 0;
  const inducedMs = Math.sqrt(thrustN/(2*densityKgM3*Math.PI*radiusM**2));
  const wake = axialWakeAt(distanceM,radiusM,axialMs,inducedMs);
  const axialIncrease = wakeProfileAt({distanceM,propellerRadiusM:radiusM,axialMs,rpm,wake});
  const field = createWingSwirlField({radiusM,densityKgM3,axialMs,axialIncrease,shaftTorqueNm,shaftPowerW,
    diskPowerW:.7*shaftPowerW,spinDirection:1});
  // Figure 31(b), unmarked propeller-only curve, two diameters downstream.
  const samples = [[.5,4.9],[.75,4.7]].map(([radius,feetPerSecond])=>{
    const measuredMs = feetPerSecond*.3048;
    const predictedMs = Math.abs(field.velocityAt(radius*radiusM,0)[2]);
    return {radius,measuredMs,predictedMs,measuredToPredicted:measuredMs/predictedMs};
  });
  const fraction = Math.round(100*samples.reduce((sum,row)=>sum+row.measuredToPredicted,0)/samples.length)/100;
  return {rotor:'DA4002 5 in',rpm,thrustN,shaftTorqueNm,samples,sensitivityTorqueFraction:fraction,
    velocitySource:SWIRL_EVIDENCE.wakeProfiles+'#page=23',
    coefficientSource:'https://m-selig.ae.illinois.edu/props/volume-2/data/da4002_5x3.75_static_1121md.txt'};
}

async function runCase({runtime,files,id,old,prior,swirlTorqueFraction}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {bodyToWorld} = await fly('rigid-body');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const {wheelContactLoads} = await fly('wheel-contact');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const installationTable = {...read(path.join(repo,tablePath)),swirlPolar:read(path.join(repo,polarPath))};
  const settings = {stabilizeClimbLimit:true,powerLimitW:old.powerLimitW,groundEffectTable:read(path.join(repo,wingPath)),installationTable};
  const baseOptions = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both'};
  const build = wingSwirl=>createCalmClimb(bench,{...settings,installationOptions:{...baseOptions,
    ...(wingSwirl?{wingSwirl,swirlTorqueFraction}:{})}});
  const baseline = build(null), attached = build('attached'), model = build('section');
  assert.equal(model.takeoff.controller.rotationSpeedMs,11);

  const frozen = old.terminal, controls = old.terminalLoad.controls;
  const base = loads(baseline,frozen,controls);
  assert.ok(Math.abs(base.netUpN-prior.modes.both.atIdenticalState.netUpN)<1e-9);
  const oldState = {reference:base,attached:loads(attached,frozen,controls),section:loads(model,frozen,controls)};
  assert.equal(oldState.section.thrustN,base.thrustN);
  assert.ok(Math.abs(oldState.section.netUpN-base.netUpN-oldState.section.swirl.summary.netUpN)<1e-9);

  const run = runCalmClimb(model,{observationEndS:15,...old.integration});
  const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
  const saturated = run.trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
  const ratesOk = run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
    const value = row.actuators[key], previous = run.trace[i-1];
    return Number.isFinite(value)&&value>=limit.min&&value<=limit.max&&
      (!previous||Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
  }));
  const {rotation,liftoff,events} = run.baseline;
  const terminal = loads(model,run.state,run.actuators);
  const ground = run.trace.filter(row=>row.phase==='accelerate');
  const groundRoll = [3,5,7,8.5].flatMap(target=>{
    const row = ground.find(entry=>entry.airspeedMs>=target);
    if (!row) return [];
    return [{targetSpeedMs:target,timeS:row.timeS,airspeedMs:row.airspeedMs,
      section:summarized(row.air.installation?.wingSwirl),aileronDeg:row.actuators.aileronDeg}];
  });
  const last = run.trace.at(-1);
  const result = {integration:old.integration,powerLimitW:old.powerLimitW,rotationTriggerMs:11,
    accepted:run.ok&&run.fullyCalibrated&&site.ok&&!saturated&&ratesOk&&run.state.timeS>=15-1e-8,
    reason:run.reason,site:site.status,saturated,ratesOk,rotation,liftoff,
    clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
    lastRecorded:{phase:last.phase,timeS:last.timeS,airspeedMs:last.airspeedMs},
    oldState,groundRoll,terminal,previousSeparationMs:prior.modes.both.terminal.airspeedMs,
    separationEvents:events.filter(event=>event.type==='separation').slice(-3)};
  console.log(JSON.stringify({id,step:old.integration.maxSubstepS,reason:run.reason,rotation:rotation?.airspeedMs,
    terminal:terminal.airspeedMs,oldStateSection:oldState.section.swirl.summary,
    oldStateAttached:oldState.attached.swirl.summary}));
  return result;

  function loads(model,state,actuators) {
    const {environment,propulsion} = model.takeoff;
    const air = calibratedAirLoads(bench.air,state,environment,actuators);
    const prop = propulsionLoads(propulsion,state,environment,actuators.throttle);
    const up = force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    const info = air.installation?.wingSwirl;
    const contacts = wheelContactLoads(bench.gearProfile.gear,state).contacts;
    return {timeS:state.timeS,airspeedMs:air.airspeedMs,netUpN:up(air.forceBodyN)+up(prop.forceBodyN)-bench.body.massKg*bench.gravityMs2,
      thrustN:prop.thrustN,shaftTorqueNm:prop.shaftTorqueNm,propellerReactionRollNm:prop.reactionMomentBodyNm[0],
      aileronDeg:actuators.aileronDeg,elevatorDeg:actuators.elevatorDeg,
      wheels:contacts.map(({id,normalN,gapM})=>({id,normalN,gapM})),
      swirl:info?{summary:summarized(info),strips:[...info.strips].sort((a,b)=>a.spanM-b.spanM)}:null};
  }
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-wing-swirl-verification.json'),mode='full'] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  assert.ok(['full','reduced'].includes(mode));
  const old = read(path.join(repo,originalPath)), redirection = read(path.join(repo,redirectionPath));
  for (const [file,digest] of Object.entries({...old.sourceSha256,...redirection.sourceSha256})) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale trainer evidence: '+file);
  }
  const polar = read(path.join(repo,polarPath));
  assert.equal(polar.generatorSha256,fileHash(path.join(repo,generatorPath)));
  const {files} = trainerResearchInputs(directory);
  const fieldChecks = checkField();
  const staticCheck = staticBenchmark();
  const swirlTorqueFraction = mode==='full'?1:staticCheck.sensitivityTorqueFraction;
  const cases = await withTrainerRuntime('trainer-wing-swirl-',patches,async runtime=>
    Promise.all(redirection.cases.map(async ({id,resolutions})=>{
      const earlier = old.cases.find(row=>row.id===id);
      const runs = await Promise.all(resolutions.map((prior,i)=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,prior,old:earlier.runs[i],swirlTorqueFraction}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Swirl worker exited '+code)));
      })));
      const [a,b] = runs;
      const clearanceDeltaM = a.clearanceDistanceM===null||b.clearanceDistanceM===null?null:
        Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
      return {id,runs,comparison:{classificationAgrees:a.reason===b.reason&&a.accepted===b.accepted,
        terminalSpeedDeltaMs:Math.abs(a.terminal.airspeedMs-b.terminal.airspeedMs),
        clearanceDeltaM,clearanceLimitM:old.limits.clearanceDistanceM}};
    })));
  assert.equal(cases.length,3);
  const inputs = [originalPath,redirectionPath,polarPath,generatorPath,'simulation/runtime/trainer-propwash-swirl.js',
    'simulation/trainer-wing-swirl.runtime.patch','scripts/verify-trainer-wing-swirl.mjs'];
  const report = {schemaVersion:1,trainerValidated:false,problem4Closed:false,model:SWIRL_EVIDENCE,fieldChecks,
    staticCheck,swirlTorqueFraction,
    cases,sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
