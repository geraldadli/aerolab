// Offline evidence. Apply ground-roll commands to an isolated copy of the ranked solver.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { compareRefs, prepare, refinementLimits } from './run-trainer-span-search.mjs';

const [originalDirectory, trialDirectory, output, mode, ...choices] = process.argv.slice(2);
if (!originalDirectory || !trialDirectory || !output || !['audit', 'screen', 'verify'].includes(mode)) {
  throw new Error('Usage: node scripts/verify-trainer-sd7037-takeoff.mjs <span search> <SD7037 inputs> <output> <audit|screen|verify> [elevatorDeg,lateThrottle,noseShortenMm,rotationThrottle,throttleRampStartMs,rotationElevatorBiasDeg ...] [--wind=value] [--contact-rotation]');
}
const read = file => JSON.parse(readFileSync(file, 'utf8'));
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const previous = read(new URL('../docs/trainer-sd7037-airfoil-trial.json', import.meta.url));
const candidate = previous.input.candidateId;
const originalSource = ['high.json', 'low.json'].map(name => path.join(originalDirectory, candidate, name));
const trialSource = ['high.json', 'low.json'].map(name => path.join(trialDirectory, candidate, name));
assert.deepEqual(originalSource.map(hash), previous.baseline.coefficientsSha256);
assert.deepEqual(trialSource.map(hash), previous.trial.coefficientsSha256);
assert.equal(refinementLimits.clearanceDistanceM, .05);

const runtime = prepare(path.resolve(trialDirectory), true);
function editRuntime(name, replacements) {
  const file = path.join(runtime, name + '.js');
  let source = readFileSync(file, 'utf8').replaceAll('\r\n', '\n');
  for (const [before, after] of replacements) {
    assert.equal(source.split(before).length, 2, `Ground-roll insertion point changed in ${name}.`);
    source = source.replace(before, after);
  }
  writeFileSync(file, source);
}
editRuntime('calm-takeoff', [
["if(key!=='powerLimitW')", "if(!['powerLimitW','groundElevatorDeg','lateThrottle','rotationThrottle','throttleRampStartMs','rotationElevatorBiasDeg','contactRotation'].includes(key))"],
["  initializeCalibratedGround(bench);", `  const {groundElevatorDeg=0,lateThrottle=1,rotationThrottle=.45,throttleRampStartMs=8,rotationElevatorBiasDeg=0,contactRotation=false}=options;
  if(!Number.isFinite(groundElevatorDeg)||groundElevatorDeg<ACTUATOR_LIMITS.elevatorDeg.min||groundElevatorDeg>ACTUATOR_LIMITS.elevatorDeg.max||
     !Number.isFinite(lateThrottle)||lateThrottle<=0||lateThrottle>1||
     !Number.isFinite(rotationThrottle)||rotationThrottle<=0||rotationThrottle>.45||
     !Number.isFinite(throttleRampStartMs)||throttleRampStartMs<3||throttleRampStartMs>8||
     !Number.isFinite(rotationElevatorBiasDeg)||rotationElevatorBiasDeg< -4||rotationElevatorBiasDeg>0)throw new RangeError('Unsupported ground-roll control setting.');
  initializeCalibratedGround(bench);`],
['rotationThrottle:.45,', 'rotationThrottle,'],
['lateralControlEnableMs:7}', 'lateralControlEnableMs:7,groundElevatorDeg,lateThrottle,throttleRampStartMs,rotationElevatorBiasDeg,contactRotation}'],
['  if(v.speed>=c.lateralControlEnableMs){', `  if(phase==='rotate'&&c.rotationElevatorBiasDeg!==0){
    // Fade the nose-up assist before approaching the calibrated pitch-rate limit.
    const pitchRateFraction=w[1]*model.bench.air.trainer.data.model.chordM/(2*v.speed*.003);
    requested.elevatorDeg+=c.rotationElevatorBiasDeg*clamp((.72-pitchRateFraction)/.37,0,1);
  }
  if(v.speed>=c.lateralControlEnableMs){`],
['  if(guidance)requested.throttle=guidance.throttle;', `  if(guidance)requested.throttle=guidance.throttle;
  if(phase==='accelerate'){
    const blend=clamp((v.speed-8)/2.5,0,1);
    requested.elevatorDeg=c.groundElevatorDeg*blend;
    const powerBlend=clamp((v.speed-c.throttleRampStartMs)/(10.5-c.throttleRampStartMs),0,1);
    requested.throttle=1-(1-c.lateThrottle)*powerBlend;
  }`],
['  record();\n  for(let tick=', '  let peakSupportedRotation=null;\n  record();\n  for(let tick='],
['      const initialActuators=actuators;', `      const initialActuators=actuators;
      let tickRotation=null, tickPeak=null;
      const observeContactStep=phase==='rotate'?(state,contact)=>{
        if(contact.contacts.find(w=>w.id==='nose').gapM<=.001||
            !contact.contacts.some(w=>w.id.startsWith('main')&&w.normalN>0))return;
        const pitchDeg=eulerFromQuaternion(state.orientationBodyToWorld)[1]/rad;
        if(pitchDeg>(tickPeak?.pitchDeg??-Infinity)){
          tickPeak={timeS:state.timeS,positionWorldM:state.positionWorldM,pitchDeg,state,
            actuators:actuatorRamp(initialActuators,command.requested,Math.max(0,Math.min(dt,state.timeS-startTime))).achieved};
        }
        if(pitchDeg>.25&&!tickRotation)tickRotation=tickPeak;
      }:null;`],
['      },{maxSubstepS});', '      },{maxSubstepS,observeContactStep});'],
['      if(rotation&&!rotationEstablished&&now.euler', `      if(tickPeak&&tickPeak.pitchDeg>(peakSupportedRotation?.pitchDeg??-Infinity))peakSupportedRotation=tickPeak;
      if(model.controller.contactRotation&&!rotationEstablished&&tickRotation)rotationEstablished=tickRotation;
      if(rotation&&!rotationEstablished&&now.euler`],
['trace,events,diagnostics:{partialAirStages', 'trace,events,peakSupportedRotation,diagnostics:{partialAirStages']
]);
editRuntime('wheel-contact', [
  ['    previous=current;', '    options.observeContactStep?.(s,current);\n    previous=current;']
]);
editRuntime('calibrated-gear', [
  ['import {createState}', 'import {createState,quaternionFromEuler,bodyToWorld}'],
  ['  const targets=', `  const {noseShortenM=0,...contactOptions}=options;
  if(!Number.isFinite(noseShortenM)||noseShortenM<0||noseShortenM>.01)throw new RangeError('Unsupported nose gear change.');
  const targets=`],
  ['...options};', '...contactOptions};'],
  ['  const rear=baseline.wheels[0].offsetBodyM[0],front=baseline.wheels[2].offsetBodyM[0];', `  const rearStation=baseline.wheels[0].offsetBodyM;
  const frontStation=baseline.wheels[2].offsetBodyM.map((v,i)=>i===2?v-noseShortenM:v);
  const parkAttitude=quaternionFromEuler(0,Math.atan2(-noseShortenM,frontStation[0]-rearStation[0]),0);
  const [rear,,parkContactDownM]=bodyToWorld(parkAttitude,rearStation);
  const [front]=bodyToWorld(parkAttitude,frontStation);`],
  ['return {...w,springNPerM', 'return {...w,offsetBodyM:w.id===\'nose\'?frontStation:w.offsetBodyM,springNPerM'],
  ['version:CALIBRATED_GEAR_VERSION,targets,', 'version:CALIBRATED_GEAR_VERSION,targets,noseShortenM,parkAttitude,parkContactDownM,'],
  ['runwayDownM-.18+profile.targets.staticSagM', 'runwayDownM-profile.parkContactDownM+profile.targets.staticSagM'],
  ['orientationBodyToWorld:[1,0,0,0]', 'orientationBodyToWorld:profile.parkAttitude']
]);
editRuntime('aircraft-clearance', [
  ['createTrainerEnvelope(trainer){', 'createTrainerEnvelope(trainer,noseShortenM=0){'],
  ['    parts.push({id:`${id}-wheel`', "    const shorten=id==='nose'?noseShortenM:0;\n    parts.push({id:`${id}-wheel`"],
  ['centerBodyM:[x,y,.15]', 'centerBodyM:[x,y,.15-shorten]'],
  ['centerBodyM:[x,y,.075],halfSizeM:[.01,.01,.075]', 'centerBodyM:[x,y,.075-shorten/2],halfSizeM:[.01,.01,.075-shorten/2]']
]);
editRuntime('calm-climb', [
  ['envelope:createTrainerEnvelope(bench.air.trainer)', 'envelope:createTrainerEnvelope(bench.air.trainer,bench.gearProfile.noseShortenM)']
]);

const fly = name => import(pathToFileURL(path.join(runtime, name + '.js')).href);
const [{ createTrainer3D }, { createCalibratedGround, calibratedGroundLoads },
  { createCalmTakeoff, runCalmTakeoff }, { createCalmClimb, runCalmClimb },
  { bodyToWorld, airRelativeVelocityBody, eulerFromQuaternion }, { propulsionLoads },
  { ACTUATOR_LIMITS }, { assessFlightSite, createFlightSite }, { assessCrosswindClimb }, { verifyTrimTrace }] =
  await Promise.all([
    ...['trainer-3d', 'calibrated-ground', 'calm-takeoff', 'calm-climb', 'rigid-body', 'trainer-propulsion',
      'flight-actuators', 'flight-site', 'crosswind-assessment'].map(fly),
    import('./verify-trim-trace.mjs')
  ]);

const windOption = choices.find(choice => choice.startsWith('--wind='));
const contactRotation = choices.includes('--contact-rotation');
const requestedSettings = choices.filter(choice => choice !== windOption && choice !== '--contact-rotation');
const settings = requestedSettings.length ? requestedSettings.map(choice => {
  const [elevator, throttle, noseShortenMm = '0', rotationThrottle = '.45', throttleRampStartMs = '8', rotationElevatorBiasDeg = '0', ...extra] = choice.split(',');
  assert.ok(elevator && throttle && !extra.length, 'Expected a ground-roll setting.');
  return { groundElevatorDeg: Number(elevator), lateThrottle: Number(throttle), noseShortenMm: Number(noseShortenMm),
    rotationThrottle: Number(rotationThrottle), throttleRampStartMs: Number(throttleRampStartMs),
    rotationElevatorBiasDeg: Number(rotationElevatorBiasDeg) };
}) : [{ groundElevatorDeg: 0, lateThrottle: 1, noseShortenMm: 0 }];
const allWinds = [0, -.10, .10];
const winds = windOption === undefined ? allWinds : [Number(windOption.split('=')[1])];
assert.ok(winds.every(wind => allWinds.includes(wind)));
const resolutions = [
  { maxSubstepS: .0005, airStepS: .0025 },
  { maxSubstepS: .00025, airStepS: .00125 }
];
const trialTrainer = createTrainer3D(read(trialSource[0]));
const trialLowSpeed = read(trialSource[1]);
const degrees = 180 / Math.PI;

function forceSample(model, environment, state, actuators) {
  const loads = calibratedGroundLoads(model.bench, state, environment, actuators);
  const propulsion = propulsionLoads(model.propulsion, state, environment, actuators.throttle);
  const q = state.orientationBodyToWorld;
  const [bank, pitch, heading] = eulerFromQuaternion(q);
  const airUpN = -bodyToWorld(q, loads.air.forceBodyN)[2];
  const thrustUpN = -bodyToWorld(q, propulsion.forceBodyN)[2];
  const weightN = model.bench.body.massKg * model.bench.gravityMs2;
  return { timeS: state.timeS, distanceM: state.positionWorldM[0],
    airspeedMs: Math.hypot(...airRelativeVelocityBody(state, environment.windWorldMs)),
    pitchDeg: pitch * degrees, bankDeg: bank * degrees, headingDeg: heading * degrees,
    alphaDeg: loads.air.conditions?.alphaDeg ?? null, pitchRateDegS: state.angularVelocityBodyRadS[1] * degrees,
    verticalSpeedMs: -state.velocityWorldMs[2], airUpN, thrustUpN, weightN, upMinusWeightN: airUpN + thrustUpN - weightN,
    airPitchNm: loads.air.momentBodyNm[1], thrustPitchNm: propulsion.momentBodyNm[1],
    wheelPitchNm: loads.wheel.momentBodyNm[1], controls: actuators,
    wheels: loads.wheel.contacts.map(({ id, normalN, gapM }) => ({ id, normalN, gapM })) };
}

function simulate(bench, tune, wind, steps, full) {
  const { noseShortenMm, ...tunedCommands } = tune;
  const commands = { ...tunedCommands, contactRotation };
  const climb = full ? createCalmClimb(bench, { ...commands, stabilizeClimbLimit: true }) : null;
  const model = climb?.takeoff ?? createCalmTakeoff(bench, commands);
  assert.equal(model.controller.rotationSpeedMs, 11);
  assert.equal(model.controller.periodS, .01);
  const { maxSubstepS } = steps;
  const flight = full ? runCalmClimb(climb, { ...steps, takeoffCrosswindMs: wind, observationEndS: 15 }) : null;
  const roll = flight?.baseline ?? runCalmTakeoff(model, { maxSubstepS, takeoffCrosswindMs: wind,
    ...(mode === 'screen' ? { maxTimeS: tune.lateThrottle < .15 ? 10 : 6 } : {}) });
  const trace = flight?.trace ?? roll.trace;
  const groundRows = trace.filter(row => row.phase === 'accelerate');
  const measure = row => forceSample(model, roll.environment, row.state, row.actuators);
  const rotationRow = roll.rotation && trace.find(row => Math.abs(row.timeS - roll.rotation.timeS) < 1e-8);
  const establishedRow = roll.rotationEstablished && trace.find(row => Math.abs(row.timeS - roll.rotationEstablished.timeS) < 1e-8);
  const liftoffRow = roll.liftoff && trace.find(row => row.timeS === roll.liftoff.timeBracketS[1]);
  if (roll.rotation) assert.ok(roll.rotation.airspeedMs >= 11);
  const groundSamples = [8, 9, 10, 10.7, 10.8, 10.9, 10.95].flatMap(speed => {
    const row = groundRows.find(sample => sample.airspeedMs >= speed);
    return row ? [{ targetSpeedMs: speed, ...measure(row) }] : [];
  });
  const lastGround = measure(groundRows.at(-1));
  const parked = measure(groundRows[0]);
  assert.ok(parked.wheels.every(wheel => wheel.normalN > 0));
  assert.ok(Math.abs(parked.wheels.reduce((sum, wheel) => sum + wheel.normalN, 0) - parked.weightN) < 1e-8);
  const atRotation = rotationRow ? measure(rotationRow) : null;
  const rotationEstablished = establishedRow ? measure(establishedRow) :
    roll.rotationEstablished?.state ? measure(roll.rotationEstablished) : null;
  const peakSupportedRotation = roll.peakSupportedRotation ? measure(roll.peakSupportedRotation) : null;
  const mainWheels = wheels => wheels.filter(wheel => wheel.id.startsWith('main'));
  const mainWheelsLoaded = Boolean(atRotation && mainWheels(atRotation.wheels).every(wheel => wheel.normalN > 0));
  const allWheelsLoaded = Boolean(atRotation && atRotation.wheels.every(wheel => wheel.normalN > 0));
  const mainWheelsHeld = Boolean(mainWheelsLoaded &&
    groundRows.every(row => mainWheels(row.contacts).every(wheel => wheel.normalN > 0)) &&
    !roll.events.some(event => event.wheel.startsWith('main') && event.type === 'separation' &&
      event.timeBracketS[1] <= roll.rotation.timeS));
  const fullWheelSequence = Boolean(roll.ok && mainWheelsHeld && rotationEstablished && roll.liftoff &&
    roll.rotation.timeS < rotationEstablished.timeS && rotationEstablished.timeS < roll.liftoff.timeBracketS[1]);
  const firstUnloaded = groundRows.find(row => row.contacts.some(wheel => wheel.normalN === 0));
  const limitsOk = trace.every((row, i) => Object.entries(ACTUATOR_LIMITS).every(([key, limit]) => {
    const value = row.actuators[key];
    return value >= limit.min && value <= limit.max &&
      (!i || Math.abs(value - trace[i - 1].actuators[key]) <= limit.rate * (row.timeS - trace[i - 1].timeS) + 1e-8);
  }));
  const commandsUnsaturated = trace.every(row => !Object.values(row.actuatorStatus?.saturated ?? {}).some(Boolean));
  const pathCheck = full && flight.crosswindExperiment ? assessCrosswindClimb(flight) : null;
  const site = flight && (pathCheck?.site ?? assessFlightSite(flight.envelope, createFlightSite(), trace, { sourceRunOk: flight.ok }));
  const clearance = flight?.clearanceEvent;
  const clearanceRow = clearance && trace.find(row => row.timeS === clearance.timeBracketS[1]);
  const minimumGroundGeometryM = flight ? Math.min(...trace.filter(row => row.phase !== 'climb').flatMap(row =>
    row.clearance.parts.filter(part => !/(?:-wheel|-strut)$/.test(part.id)).map(part => part.heightM))) : null;
  const siteObstacle = site?.site?.obstacles[0];
  const obstacleSamples = siteObstacle && site.samples?.filter(row =>
    row.bounds.max[0] >= siteObstacle.minWorldM[0] - site.site.contactMarginM &&
    row.bounds.min[0] <= siteObstacle.maxWorldM[0] + site.site.contactMarginM);
  return { wind, steps, tune, rollPassed: roll.ok, reason: (flight ?? roll).reason,
    atRotation, rotationEstablished, peakSupportedRotation, mainWheelsLoaded, allWheelsLoaded, mainWheelsHeld, fullWheelSequence, limitsOk, commandsUnsaturated,
    calibratedRotation: roll.diagnostics.calibratedRotation, firstUnloaded: firstUnloaded ? measure(firstUnloaded) : null,
    liftoff: roll.liftoff, liftoffEnergyWh: liftoffRow?.energyWh ?? null, liftoffForces: liftoffRow ? measure(liftoffRow) : null,
    groundSamples, parked, lastGround, stop: forceSample(model, roll.environment, roll.state, roll.actuators),
    lastWheelEvents: roll.events.slice(-9), sustained: flight?.sustained ?? null,
    clearance: clearance ? { distanceM: clearanceRow.state.positionWorldM[0],
      energyWh: clearanceRow.energyWh, heightM: clearance.minimumHeightM, timeS: clearance.timeBracketS[1] } : null,
    siteStatus: site?.status ?? null, pathReasons: pathCheck?.reasons ?? [], minimumGroundGeometryM,
    obstacleMarginM: obstacleSamples?.length ? Math.min(...obstacleSamples.map(row => row.minimumHeightM + siteObstacle.minWorldM[2])) : null,
    obstaclePassedS: site?.passages?.[0]?.timeBracketS?.[1] ?? null,
    end: flight?.state ?? roll.state,
    accepted: fullWheelSequence && limitsOk && commandsUnsaturated && roll.diagnostics.calibratedRotation &&
      (!flight || flight.ok && flight.fullyCalibrated && minimumGroundGeometryM > 0 && site.ok &&
        (pathCheck?.accepted ?? true) && verifyTrimTrace(flight).valid)
  };
}

const trialBench = tune => createCalibratedGround(trialTrainer, trialLowSpeed, { noseShortenM: tune.noseShortenMm / 1000 });
const referenceTune = { groundElevatorDeg: 0, lateThrottle: 1, noseShortenMm: 0 };
function runTrial(bench, tune, wind, steps) {
  const result = simulate(bench, tune, wind, steps, mode === 'verify');
  console.log(JSON.stringify({ wind, stepMs: 1e3 * steps.maxSubstepS, tune,
    rotationWheelsN: result.atRotation?.wheels.map(wheel => wheel.normalN), peakSupportedPitch: result.peakSupportedRotation?.pitchDeg,
    controlledLiftoff: result.fullWheelSequence, clearanceM: result.clearance?.distanceM,
    reason: result.reason, accepted: result.accepted }));
  return result;
}
const runs = mode === 'audit'
  ? [createCalibratedGround(createTrainer3D(read(originalSource[0])), read(originalSource[1])), trialBench(referenceTune)]
    .flatMap((bench, i) => winds.flatMap(wind => resolutions.map(steps => ({
      profile: i === 0 ? 'NACA 2412' : 'SD7037', ...simulate(bench, referenceTune, wind, steps, false)
    }))))
  : settings.flatMap(tune => {
    const bench = trialBench(tune);
    return (mode === 'screen' ? [0] : winds).flatMap(wind =>
      (mode === 'screen' ? resolutions.slice(0, 1) : resolutions).map(steps => runTrial(bench, tune, wind, steps)));
  });
const refinement = mode === 'verify' ? settings.flatMap((tune, i) => winds.map((wind, j) => {
  const at = (i * winds.length + j) * resolutions.length;
  const refinementInput = row => ({ ...row, liftoffS: row.liftoff?.timeBracketS[1],
    liftoffDistanceM: row.liftoff?.positionWorldM[0], clearanceS: row.clearance?.timeS,
    distanceTo15mM: row.clearance?.distanceM, energyTo15mWh: row.clearance?.energyWh });
  const [standard, half] = runs.slice(at, at + resolutions.length).map(refinementInput);
  const comparison = compareRefs(standard, half);
  return { tune, wind, ...comparison, passed: standard.accepted && half.accepted && comparison.passed };
})) : [];
writeFileSync(output, JSON.stringify({ mode, contactRotation, rotationTriggerMs: 11, clearanceToleranceM: refinementLimits.clearanceDistanceM,
  input: previous.input, runs, refinement }, null, 2) + '\n');
console.log(JSON.stringify(runs.map(r => ({ profile: r.profile, wind: r.wind, groundStepMs: 1e3 * r.steps.maxSubstepS,
  tune: r.tune, rotation: r.atRotation?.airspeedMs, rotationWheelsN: r.atRotation?.wheels.map(wheel => wheel.normalN),
  established: r.rotationEstablished?.timeS, liftoff: r.liftoff?.positionWorldM[0],
  stopSpeed: r.stop.airspeedMs, clearance: r.clearance?.distanceM, reason: r.reason, accepted: r.accepted }))));
if (refinement.length) console.log(JSON.stringify(refinement));
