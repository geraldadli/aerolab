// Verify the rebuilt lower-incidence trainer on the isolated 450 W ranking solver.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
import { compareRefs, prepare, refinementLimits } from './run-trainer-span-search.mjs';
import { verifyTrimTrace } from './verify-trim-trace.mjs';

const [directory, output, stage = 'takeoff', windArgument, powerArgument] = process.argv.slice(2);
if (!directory || !output || !['takeoff', 'clearance'].includes(stage)) {
  throw new Error('Usage: node scripts/verify-trainer-sd7037-incidence.mjs <data> <report.json> [takeoff|clearance] [wind|all] [late-throttle,rotation-throttle,elevator-assist-deg]');
}
const repo = fileURLToPath(new URL('../', import.meta.url));
const read = file => JSON.parse(readFileSync(file, 'utf8'));
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const winds = windArgument === 'all' ? [0, -.1, .1] :
  windArgument === undefined ? (stage === 'takeoff' ? [0] : [0, -.1, .1]) : [Number(windArgument)];
assert.ok(winds.every(wind => [0, -.1, .1].includes(wind)));
const settings = powerArgument?.split(',').map(Number);
const [lateThrottle, rotationThrottle, elevatorAssistDeg] = settings ?? [1, .45, 0];
assert.ok(!settings || settings.length === 3);
assert.ok(lateThrottle > 0 && lateThrottle <= 1 && rotationThrottle > 0 && rotationThrottle <= .45);
assert.ok(elevatorAssistDeg <= 0 && elevatorAssistDeg >= -2);
const previous = read(new URL('../docs/trainer-sd7037-airfoil-trial.json', import.meta.url));
const input = read(path.join(directory, 'incidence-input.json'));
assert.equal(input.candidateId, previous.input.candidateId);
assert.equal(input.coordinateSha256, previous.input.coordinateSha256);
assert.equal(input.mainWing, 'SD7037');
assert.equal(input.generatorSha256, hash(new URL('../simulation/generate_trainer_sd7037_incidence.py', import.meta.url)));
assert.equal(refinementLimits.clearanceDistanceM, .05);
const folder = path.join(directory, input.candidateId);
function loadRegime(regime) {
  const grid = path.join(folder, regime + '.json');
  const heldOut = path.join(folder, regime + '-holdout.json');
  assert.equal(hash(grid), input.tables[regime].tableSha256);
  assert.equal(hash(heldOut), input.tables[regime].holdoutSha256);
  const data = read(grid), direct = read(heldOut);
  assert.equal(data.provenance.airfoil, input.mainWing);
  assert.equal(data.provenance.incidenceDeltaDeg, input.incidenceDeltaDeg);
  assert.equal(data.provenance.coordinateSha256, input.coordinateSha256);
  for (const [file, sha256] of Object.entries(data.provenance.sourceSha256)) {
    assert.equal(hash(path.join(repo, file)), sha256, file);
  }
  assert.equal(direct.length, 160);
  return { data, direct };
}
const high = loadRegime('high'), low = loadRegime('low');
const model = high.data.model, reference = previous.trial.model;
assert.deepEqual(model, low.data.model);
const expected = structuredClone(reference);
for (const section of expected.geometry.wing) section[4] += input.incidenceDeltaDeg;
// AeroSandbox recomputes the projected reference dimensions when sections twist.
for (const field of ['wingAreaM2', 'spanM', 'chordM']) {
  assert.ok(Math.abs(model[field] / reference[field] - 1) < .001, field);
  expected[field] = model[field];
}
const sparScreen = reference.search.assumedSparStressPa * model.spanM / reference.spanM;
assert.ok(Math.abs(model.search.assumedSparStressPa - sparScreen) < .001);
expected.search.assumedSparStressPa = model.search.assumedSparStressPa;
assert.deepEqual(model, expected, 'Only the main wing mounting angle can change in this comparison.');

const runtime = prepare(path.resolve(directory), true);
const fallbackFile = path.join(runtime, 'low-speed-air.js');
const fallback = readFileSync(fallbackFile, 'utf8');
const wingPanel = '6*spanScale/chordScale,2,d,2,';
assert.equal(fallback.split(wingPanel).length, 3, 'Expected two main-wing panel definitions.');
writeFileSync(fallbackFile, fallback.replaceAll(wingPanel, '6*spanScale/chordScale,m.geometry.wing[0][4],d,2,'));
if (settings) {
  const file = path.join(runtime, 'calm-takeoff.js');
  let source = readFileSync(file, 'utf8');
  function edit(before, after) {
    assert.equal(source.split(before).length, 2, 'Unexpected takeoff controller source.');
    source = source.replace(before, after);
  }
  edit('rotationThrottle:.45,', `rotationThrottle:${rotationThrottle},`);
  edit('  if(guidance)requested.throttle=guidance.throttle;', `  if(guidance)requested.throttle=guidance.throttle;
  if(phase==='accelerate')requested.throttle=1-(1-${lateThrottle})*clamp((v.speed-5)/5.5,0,1);`);
  edit('  if(v.speed>=c.lateralControlEnableMs){', `  if(phase==='rotate'){
    // Reduce the assist as the pitch rate approaches the table's bound.
    const pitchRateFraction=w[1]*model.bench.air.trainer.data.model.chordM/(2*v.speed*.003);
    requested.elevatorDeg+=${elevatorAssistDeg}*clamp((.72-pitchRateFraction)/.37,0,1);
  }
  if(v.speed>=c.lateralControlEnableMs){`);
  writeFileSync(file, source);
}
const fly = name => import(pathToFileURL(path.join(runtime, name + '.js')).href);
const [{ createTrainer3D, lookupTrainerCoefficients }, { createCalibratedGround }, { lookupLowReCoefficients },
  { createCalmTakeoff, runCalmTakeoff }, { createCalmClimb, runCalmClimb }, { createTrainerEnvelope },
  { createFlightSite, assessFlightSite }, { assessCrosswindClimb }, { ACTUATOR_LIMITS }] =
  await Promise.all(['trainer-3d', 'calibrated-ground', 'calibrated-air', 'calm-takeoff', 'calm-climb',
    'aircraft-clearance', 'flight-site', 'crosswind-assessment', 'flight-actuators'].map(fly));

const trainer = createTrainer3D(high.data);
const bench = createCalibratedGround(trainer, low.data);
const fallbackWings = bench.air.fallback.panels.filter(panel => panel.id.startsWith('wing-'));
assert.equal(fallbackWings.length, 4);
for (const panel of fallbackWings) {
  const angle = Math.atan2(-panel.chord[2], panel.chord[0]) * 180 / Math.PI;
  assert.ok(Math.abs(angle - model.geometry.wing[0][4]) < 1e-10);
}
function checkCoefficients({ data, direct }, at) {
  const errors = data.fields.map(() => 0);
  let failed = 0;
  for (const { point, coefficients } of direct) {
    const delta = at(point).map((actual, i) => Math.abs(actual - coefficients[i]));
    delta.forEach((difference, i) => { errors[i] = Math.max(errors[i], difference); });
    if (delta.some((difference, i) => difference > data.verificationGates[data.fields[i]])) failed++;
  }
  return { points: direct.length, failed, worst: Object.fromEntries(data.fields.map((field, i) => [field, errors[i]])) };
}
const checks = { high: checkCoefficients(high, point => lookupTrainerCoefficients(trainer, point)),
  low: checkCoefficients(low, point => lookupLowReCoefficients(bench.air, point)) };
const controller = createCalmTakeoff(bench);
const climb = createCalmClimb(bench, { stabilizeClimbLimit: true });
assert.equal(controller.controller.rotationSpeedMs, 11);
assert.equal(controller.controller.periodS, .01);
const steps = [{ maxSubstepS: .0005, airStepS: .0025 }, { maxSubstepS: .00025, airStepS: .00125 }];
const main = contacts => contacts.filter(wheel => wheel.id.startsWith('main'));
function checkTrace(trace) {
  return trace.every((row, i) => !Object.values(row.actuatorStatus?.saturated ?? {}).some(Boolean) &&
    Object.entries(ACTUATOR_LIMITS).every(([key, limit]) => {
      const value = row.actuators[key];
      return value >= limit.min && value <= limit.max && (!i ||
        Math.abs(value - trace[i - 1].actuators[key]) <= limit.rate * (row.timeS - trace[i - 1].timeS) + 1e-8);
    }));
}

function simulate(wind, integration) {
  const { maxSubstepS } = integration;
  const flight = stage === 'clearance' ? runCalmClimb(climb, {
    ...integration, takeoffCrosswindMs: wind, observationEndS: 15
  }) : null;
  const roll = flight?.baseline ?? runCalmTakeoff(controller, { maxSubstepS, takeoffCrosswindMs: wind });
  const trace = flight?.trace ?? roll.trace;
  const atTime = time => trace.find(row => Math.abs(row.timeS - time) < 1e-8);
  const atRotation = atTime(roll.rotation?.timeS);
  const established = atTime(roll.rotationEstablished?.timeS);
  const liftoff = atTime(roll.liftoff?.timeBracketS[1]);
  const clearance = atTime(flight?.clearanceEvent?.timeBracketS[1]);
  const supported = trace.filter(row => row.phase === 'rotate' &&
    row.contacts.find(wheel => wheel.id === 'nose').gapM > .001 &&
    main(row.contacts).some(wheel => wheel.normalN > 0));
  const peakSupportedPitchDeg = supported.length ? Math.max(...supported.map(row => row.pitchDeg)) : null;
  const hold = Boolean(atRotation && roll.rotation.airspeedMs >= 11 &&
    trace.filter(row => row.timeS <= atRotation.timeS).every(row => main(row.contacts).every(w => w.normalN > 0)) &&
    !roll.events.some(event => event.wheel.startsWith('main') && event.type === 'separation' &&
      event.timeBracketS[1] <= atRotation.timeS));
  const sequence = Boolean(hold && established && liftoff && established.pitchDeg > .25 &&
    established.contacts.find(wheel => wheel.id === 'nose').gapM > .001 &&
    main(established.contacts).some(wheel => wheel.normalN > 0) &&
    atRotation.timeS < established.timeS && established.timeS < liftoff.timeS);
  const pathCheck = flight?.crosswindExperiment ? assessCrosswindClimb(flight) : null;
  const site = flight && (pathCheck?.site ?? assessFlightSite(flight.envelope, createFlightSite(), trace, { sourceRunOk: flight.ok }));
  const takeoffGeometry = flight && Math.min(...trace.filter(row => row.phase !== 'climb').flatMap(row =>
    row.clearance.parts.filter(part => !/(?:-wheel|-strut)$/.test(part.id)).map(part => part.heightM)));
  const obstacle = site?.site?.obstacles[0];
  const passage = obstacle && site.samples?.filter(row => row.bounds.max[0] >= obstacle.minWorldM[0] - site.site.contactMarginM &&
    row.bounds.min[0] <= obstacle.maxWorldM[0] + site.site.contactMarginM);
  const gates = { takeoff: roll.ok && sequence, rotationCalibration: roll.diagnostics.calibratedRotation,
    controls: checkTrace(trace), aeroHoldout: checks.high.failed === 0 && checks.low.failed === 0,
    ...(flight ? { climb: flight.ok && flight.fullyCalibrated, clearance: Boolean(clearance?.clearance.cleared),
      site: site.ok, groundGeometry: takeoffGeometry > 0, path: pathCheck?.accepted ?? true,
      trim: flight.ok && verifyTrimTrace(flight).valid } : {}) };
  const accepted = Object.values(gates).every(Boolean);
  const summarize = row => row ? { timeS: row.timeS, pitchDeg: row.pitchDeg, speedMs: row.airspeedMs,
    distanceM: row.state.positionWorldM[0], energyWh: row.energyWh,
    wheels: row.contacts?.map(({ id, normalN, gapM }) => ({ id, normalN, gapM })) } : null;
  const result = { wind, integration, accepted, gates, rollPassed: roll.ok, hold, sequence,
    reason: (flight ?? roll).reason ?? site?.failure?.message ?? null, peakSupportedPitchDeg,
    atRotation: summarize(atRotation), rotationEstablished: summarize(established), liftoff: summarize(liftoff),
    last: summarize(trace.at(-1)), siteStatus: site?.status ?? null, pathReasons: pathCheck?.reasons ?? [],
    sustained: flight?.sustained ?? null, minimumTakeoffGeometryM: takeoffGeometry ?? null,
    liftoffTimeBracketS: roll.liftoff?.timeBracketS ?? null,
    liftoffS: liftoff?.timeS ?? null, liftoffDistanceM: liftoff?.state.positionWorldM[0] ?? null,
    clearanceS: clearance?.timeS ?? null, distanceTo15mM: clearance?.state.positionWorldM[0] ?? null,
    energyTo15mWh: clearance?.energyWh ?? null, heightAtClearanceM: clearance?.clearance.minimumHeightM ?? null,
    obstacleMarginM: passage?.length ? Math.min(...passage.map(row => row.minimumHeightM + obstacle.minWorldM[2])) : null,
    obstaclePassedS: site?.passages?.[0]?.timeBracketS?.[1] ?? null, end: flight?.state ?? roll.state };
  console.log(JSON.stringify({ wind, groundStepMs: integration.maxSubstepS * 1000, accepted: result.accepted,
    rotationSpeed: atRotation?.airspeedMs, minimumMainLoadN: atRotation && Math.min(...main(atRotation.contacts).map(w => w.normalN)),
    supportedPitch: peakSupportedPitchDeg, liftoffM: result.liftoffDistanceM, clearanceM: result.distanceTo15mM,
    energyWh: result.energyTo15mWh, reason: result.reason, failedGates: Object.keys(gates).filter(key => !gates[key]) }));
  return result;
}
const cases = winds.map(wind => {
  const [standard, half] = steps.map(integration => simulate(wind, integration));
  const refinement = stage === 'clearance' ? compareRefs(standard, half) : null;
  return { wind, standard, half, refinement, accepted: standard.accepted && half.accepted && (refinement?.passed ?? true) };
});
const sourceFiles = ['scripts/verify-trainer-sd7037-incidence.mjs', 'scripts/run-trainer-span-search.mjs',
  'simulation/trainer-span-search.runtime.patch', 'simulation/trainer-climb-limit.runtime.patch'];
writeFileSync(output, JSON.stringify({ schemaVersion: 1, stage, input, checks, model,
  controllers: { lateThrottle, rotationThrottle, elevatorAssistDeg },
  sourceSha256: Object.fromEntries(sourceFiles.map(file => [file, hash(path.join(repo, file))])),
  envelope: createTrainerEnvelope(trainer), id: input.candidateId, rotationTriggerMs: 11, refinementLimits, cases
}, null, 2) + '\n');
