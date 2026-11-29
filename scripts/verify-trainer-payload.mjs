import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { loadedMassProperties, GRAVITY_MS2 } from '../simulation/trainer-payload.mjs';
import { preparePayloadRuntime } from './stage-trainer-payload.mjs';
import { compareRefs, refinementLimits } from './run-trainer-span-search.mjs';
import { verifyTrimTrace } from './verify-trim-trace.mjs';
import { airflowSamples, probeAirflowBoundaries } from './audit-trainer-airflow.mjs';

const [directory, output, mode = 'static', stationArgument = 'all', windArgument = '0', auditFlag, ...extraArgs] = process.argv.slice(2);
const airflowAudit = auditFlag === '--airflow-audit';
const wind = Number(windArgument);
const offsetMatch = stationArgument.match(/^aft-(left|right)-(\d+(?:\.\d+)?)$/);
const offsetMm = Number(offsetMatch?.[2]);
const offsetStudy = stationArgument === 'aft-centerline' || (Number.isFinite(offsetMm) && offsetMm > 0);
if (!directory || !output || !['static', 'takeoff', 'clearance'].includes(mode) ||
    (!offsetStudy && !['all', 'unloaded', 'forward', 'center', 'aft', 'aft-left', 'aft-right'].includes(stationArgument)) ||
    ![0, -.1, .1].includes(wind) || (mode === 'static' && wind !== 0) || extraArgs.length ||
    (auditFlag !== undefined && (!airflowAudit || mode !== 'clearance' || stationArgument !== 'aft-centerline'))) {
  throw new Error('Usage: node scripts/verify-trainer-payload.mjs <data> <report.json> [static|takeoff|clearance] [station or aft-centerline or aft-{left|right}-<mm>] [crosswind m/s] [--airflow-audit for aft-centerline clearance]');
}
const read = file => JSON.parse(readFileSync(file, 'utf8'));
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const checkpoint = read(new URL('../docs/trainer-sd7037-controlled-takeoff.json', import.meta.url));
const input = read(path.join(directory, 'incidence-input.json'));
assert.deepEqual(input, checkpoint.input);
function loadTable(regime) {
  const file = path.join(directory, input.candidateId, regime + '.json');
  assert.equal(hash(file), input.tables[regime].tableSha256);
  return read(file);
}
const high = loadTable('high'), low = loadTable('low');
const reference = high.model.massProperties;
const runtime = preparePayloadRuntime(directory, checkpoint.controllers, { offsetStudy, airflowAudit });
const fly = name => import(pathToFileURL(path.join(runtime, name + '.js')).href);
const [{ createTrainer3D, withTrainerPayload }, { createCalibratedGround, initializeCalibratedGround, calibratedGroundLoads },
  { createCalmTakeoff, runCalmTakeoff }, { createCalmClimb, runCalmClimb }, { createTrainerEnvelope },
  { bodyToWorld, createState, eulerFromQuaternion, quaternionFromEuler }, { cross }, { ACTUATOR_LIMITS },
  { createFlightSite, assessFlightSite }, { assessCrosswindClimb }] =
  await Promise.all(['trainer-3d', 'calibrated-ground', 'calm-takeoff', 'calm-climb', 'aircraft-clearance',
    'rigid-body', 'ground-math', 'flight-actuators', 'flight-site', 'crosswind-assessment'].map(fly));
const unloaded = createTrainer3D(high);
const baselineBench = createCalibratedGround(unloaded, low);
const referenceEnvelope = createTrainerEnvelope(unloaded);
const fuselage = referenceEnvelope.parts.find(part => part.id === 'fuselage');
const controls = { elevatorDeg: 0, aileronDeg: 0, rudderDeg: 0, throttle: 0 };
const steps = [{ maxSubstepS: .0005, airStepS: .0025 }, { maxSubstepS: .00025, airStepS: .00125 }];
const radToDeg = 180 / Math.PI;
const add = (a, b) => a.map((n, i) => n + b[i]);
const subtract = (a, b) => a.map((n, i) => n - b[i]);
const close = (a, b, tolerance = 1e-9) => assert.ok(Math.abs(a - b) < tolerance, `${a} vs ${b}`);
const nearVector = (a, b) => a.forEach((value, i) => close(value, b[i]));
const main = wheels => wheels.filter(wheel => wheel.id.startsWith('main'));

const packageMassKg = .25;
const packageDimensionsM = [.10, .06, .06];
const placements = [['unloaded', null], ['forward', .15], ['center', 0], ['aft', -.15]];
const offsetPlacements = [['aft-left', -.15, -.03], ['aft-right', -.15, .03]];
const lateralOffsetM = offsetMatch ? offsetMm / 1000 * (offsetMatch[1] === 'left' ? -1 : 1) : 0;
const positions = offsetStudy ? [[stationArgument, -.15, lateralOffsetM]] :
  stationArgument === 'all' ? placements : [...placements, ...offsetPlacements].filter(([id]) => id === stationArgument);
const cases = positions.map(([id, stationFromEmptyCgM, lateralFromCenterlineM = 0]) => {
  const station = [stationFromEmptyCgM, lateralFromCenterlineM, 0];
  const payload = stationFromEmptyCgM === null ? null : {
    massKg: packageMassKg, dimensionsM: packageDimensionsM,
    cgBodyM: add(reference.cgBodyM, station)
  };
  if (payload) {
    const position = subtract(payload.cgBodyM, reference.cgBodyM);
    assert.ok(position.every((value, i) => Math.abs(value - fuselage.centerBodyM[i]) +
      payload.dimensionsM[i] / 2 <= fuselage.halfSizeM[i]), 'Payload must fit inside the modeled fuselage.');
  }
  const mass = loadedMassProperties(reference, payload);
  const shift = subtract(mass.cgBodyM, reference.cgBodyM);
  const trainer = payload ? withTrainerPayload(unloaded, mass) : unloaded;
  const offset = trainer.referenceOffsetBodyM ?? [0, 0, 0];
  const bench = payload ? createCalibratedGround(trainer, low) : baselineBench;
  const takeoff = createCalmTakeoff(bench);
  const envelope = createTrainerEnvelope(trainer);
  assert.equal(takeoff.controller.rotationSpeedMs, 11);
  assert.equal(refinementLimits.clearanceDistanceM, .05);
  if (payload) {
    close(mass.massKg, reference.massKg + packageMassKg);
    nearVector(shift, station.map(value => packageMassKg * value / mass.massKg));
    const reducedMass = reference.massKg * packageMassKg / mass.massKg;
    const separationSquared = station.reduce((sum, x) => sum + x ** 2, 0);
    mass.inertiaBodyKgM2.forEach((row, i) => row.forEach((value, j) => {
      const intrinsic = i === j ? packageMassKg * packageDimensionsM.reduce((sum, size, axis) =>
        sum + (axis === i ? 0 : size ** 2), 0) / 12 : 0;
      const shifted = reducedMass * ((i === j ? separationSquared : 0) - station[i] * station[j]);
      close(value, reference.inertiaBodyKgM2[i][j] + intrinsic + shifted);
    }));
  }
  for (const [i, part] of envelope.parts.entries()) {
    nearVector(part.centerBodyM, add(referenceEnvelope.parts[i].centerBodyM, offset));
  }
  const parked = initializeCalibratedGround(bench);
  const loads = calibratedGroundLoads(bench, parked, takeoff.environment, controls);
  const referencePosition = state => add(state.positionWorldM, bodyToWorld(state.orientationBodyToWorld, offset));
  close(referencePosition(parked)[0], 0);
  close(referencePosition(parked)[1], 0);
  nearVector(loads.forceWorldN, [0, 0, 0]);
  nearVector(loads.momentBodyNm, [0, 0, 0]);
  assert.ok(loads.wheel.contacts.every(wheel => wheel.normalN > 0));

  // Compare equal geometry poses and motion. For a translated reference only
  // the lever arm changes, while the same flow produces the same force.
  const attitude = quaternionFromEuler(0, .25 / radToDeg, 0);
  const omega = [0, .08, 0];
  const originalState = createState({ timeS: 0, orientationBodyToWorld: attitude,
    positionWorldM: [10, 0, -.19], velocityWorldMs: [11, 0, 0], angularVelocityBodyRadS: omega });
  const loadedState = createState({ ...originalState,
    positionWorldM: subtract(originalState.positionWorldM, bodyToWorld(attitude, offset)),
    velocityWorldMs: subtract(originalState.velocityWorldMs, bodyToWorld(attitude, cross(omega, offset))) });
  // Keep the force snapshot clear of the runway while comparing aero moments.
  const atSpeed = calibratedGroundLoads(bench, loadedState, takeoff.environment, controls).air;
  const baselineAtSpeed = calibratedGroundLoads(baselineBench, originalState, takeoff.environment, controls).air;
  nearVector(atSpeed.forceBodyN, baselineAtSpeed.forceBodyN);
  nearVector(atSpeed.momentBodyNm, add(baselineAtSpeed.momentBodyNm, cross(offset, atSpeed.forceBodyN)));
  const weightN = mass.massKg * GRAVITY_MS2;
  const [rollRad, pitchRad] = eulerFromQuaternion(parked.orientationBodyToWorld);
  const staticResults = { cgBodyM: mass.cgBodyM, cgShiftM: shift, pitchInertiaKgM2: mass.inertiaBodyKgM2[1][1],
    massKg: mass.massKg, weightN, pitchDeg: pitchRad * radToDeg,
    ...(lateralFromCenterlineM !== 0 ? { rollDeg: rollRad * radToDeg } : {}),
    wheelLoadsN: Object.fromEntries(loads.wheel.contacts.map(wheel => [wheel.id, wheel.normalN])),
    snapshot11Ms: { airUpN: -bodyToWorld(attitude, atSpeed.forceBodyN)[2], pitchMomentNm: atSpeed.momentBodyNm[1],
      ...(lateralFromCenterlineM !== 0 ? { rollMomentNm: atSpeed.momentBodyNm[0] } : {}) } };
  console.log(JSON.stringify({ id, ...staticResults }));

  const boundaryProbes = airflowAudit && wind === 0 ? probeAirflowBoundaries({
    limits: bench.air.data.limits, chordM: trainer.data.model.chordM, environment: takeoff.environment,
    evaluate: velocityWorldMs => calibratedGroundLoads(bench, createState({ ...parked, velocityWorldMs,
      positionWorldM: [0, 0, -20], orientationBodyToWorld: [1, 0, 0, 0] }), takeoff.environment, controls).air
  }) : null;
  const rows = mode === 'static' ? [] : steps.map(integration => simulate(integration));
  const refinement = mode === 'clearance' ? compareRefs(...rows) : null;
  return { id, stationFromEmptyCgM, ...(id.startsWith('aft') ? { lateralFromCenterlineM } : {}),
    payload, mass, static: staticResults, rows, refinement, ...(boundaryProbes ? { boundaryProbes } : {}) };

  function simulate(integration) {
    const flight = mode === 'clearance' ? runCalmClimb(createCalmClimb(bench, { stabilizeClimbLimit: true }),
      { ...integration, observationEndS: 15, takeoffCrosswindMs: wind }) : null;
    const roll = flight?.baseline ?? runCalmTakeoff(takeoff, { maxSubstepS: integration.maxSubstepS, takeoffCrosswindMs: wind });
    const trace = flight?.trace ?? roll.trace;
    const at = time => trace.find(row => Math.abs(row.timeS - time) < 1e-8);
    const rotation = at(roll.rotation?.timeS);
    const established = at(roll.rotationEstablished?.timeS);
    const liftoff = at(roll.liftoff?.timeBracketS[1]);
    const clearance = at(flight?.clearanceEvent?.timeBracketS[1]);
    // Apply the same position, speed and deadline checks to the offset study in calm air.
    const calmPath = offsetStudy && flight && wind === 0;
    const pathRun = calmPath ? { ...flight, crosswindExperiment: { entryTimeS: roll.state.timeS } } : flight;
    const pathCheck = pathRun?.crosswindExperiment ? assessCrosswindClimb(pathRun) : null;
    const pathName = calmPath ? 'calmPath' : 'crosswindPath';
    const site = flight && (pathCheck?.site ?? assessFlightSite(flight.envelope, createFlightSite(), trace, { sourceRunOk: flight.ok }));
    const hold = Boolean(rotation && rotation.airspeedMs >= 11 &&
      trace.filter(row => row.timeS <= rotation.timeS).every(row => main(row.contacts).every(wheel => wheel.normalN > 0)) &&
      !roll.events.some(event => event.wheel.startsWith('main') && event.type === 'separation' && event.timeBracketS[1] <= rotation.timeS));
    const sequence = Boolean(hold && established && liftoff && established.pitchDeg > .25 &&
      established.timeS > rotation.timeS && established.timeS < liftoff.timeS &&
      established.contacts.find(wheel => wheel.id === 'nose').gapM > .001 &&
      main(established.contacts).some(wheel => wheel.normalN > 0));
    const controlsOk = trace.every((row, i) => !Object.values(row.actuatorStatus?.saturated ?? {}).some(Boolean) &&
      Object.entries(ACTUATOR_LIMITS).every(([key, limit]) => row.actuators[key] >= limit.min && row.actuators[key] <= limit.max &&
        (!i || Math.abs(row.actuators[key] - trace[i - 1].actuators[key]) <= limit.rate * (row.timeS - trace[i - 1].timeS) + 1e-8)));
    const minGroundM = flight && Math.min(...trace.filter(row => row.phase !== 'climb').flatMap(row =>
      row.clearance.parts.filter(part => !/(?:-wheel|-strut)$/.test(part.id)).map(part => part.heightM)));
    const gates = { rotation: roll.ok && sequence, calibratedRotation: roll.diagnostics.calibratedRotation, controls: controlsOk,
      ...(flight ? { climb: flight.ok && flight.fullyCalibrated, obstacle: site.ok, clearance: Boolean(clearance?.clearance.cleared),
        groundGeometry: minGroundM > 0, trim: flight.ok && verifyTrimTrace(flight).valid } : {}),
      ...(pathCheck ? { [pathName]: pathCheck.accepted } : {}) };
    const accepted = Object.values(gates).every(Boolean);
    const obstacle = site?.site?.obstacles[0];
    const nearObstacle = obstacle && site.samples?.filter(row =>
      row.bounds.max[0] >= obstacle.minWorldM[0] - site.site.contactMarginM &&
      row.bounds.min[0] <= obstacle.maxWorldM[0] + site.site.contactMarginM);
    const climb = flight ? trace.filter(sample => sample.phase === 'climb') : [];
    const row = { id, integration, accepted, gates, reason: (flight ?? roll).reason ?? site?.failure?.message ?? null,
      ...(pathCheck ? { [pathName]: { settleTimeS: pathCheck.settleTimeS, holdS: pathCheck.holdS,
        peakCrossTrackM: pathCheck.peakCrossTrackM, reasons: pathCheck.reasons } } : {}),
      peakClimbDriftM: climb.length ? Math.max(...climb.map(sample => Math.abs(referencePosition(sample.state)[1]))) : null,
      peakClimbBankDeg: climb.length ? Math.max(...climb.map(sample => Math.abs(sample.bankDeg))) : null,
      rotationAirspeedMs: rotation?.airspeedMs ?? null, pitchAtEstablishedDeg: established?.pitchDeg ?? null,
      mainWheelLoadsAtRotationN: rotation ? main(rotation.contacts).map(wheel => wheel.normalN) : null,
      liftoffS: liftoff?.timeS ?? null, liftoffDistanceM: liftoff ? referencePosition(liftoff.state)[0] : null,
      clearanceS: clearance?.timeS ?? null, distanceTo15mM: clearance ? referencePosition(clearance.state)[0] : null,
      energyTo15mWh: clearance?.energyWh ?? null, heightAtClearanceM: clearance?.clearance.minimumHeightM ?? null,
      obstaclePassedS: site?.passages?.[0]?.timeBracketS?.[1] ?? null,
      obstacleMarginM: nearObstacle?.length ? Math.min(...nearObstacle.map(row => row.minimumHeightM + obstacle.minWorldM[2])) : null,
      end: flight?.state ?? roll.state };
    if (!payload && accepted) {
      const archivedCase = checkpoint.cases.find(entry => entry.wind === wind);
      const archived = integration.maxSubstepS === .0005 ? archivedCase.standard : archivedCase.half;
      close(row.liftoffDistanceM, archived.liftoffDistanceM);
      if (flight) close(row.distanceTo15mM, archived.distanceTo15mM);
    }
    console.log(JSON.stringify({ ...row, end: undefined }));
    if (airflowAudit) row.airflow = airflowSamples(trace, rotation?.timeS);
    return row;
  }
});
writeFileSync(output, JSON.stringify({ schemaVersion: 1, mode, reference: 'trainer-sd7037-controlled-takeoff.json',
  input, controllers: checkpoint.controllers, rotationTriggerMs: 11, refinementLimits, packageDimensionsM, packageMassKg,
  ...(offsetStudy ? { lateralFitBoundsM: [-1, 1].map(side =>
    fuselage.centerBodyM[1] + side * (fuselage.halfSizeM[1] - packageDimensionsM[1] / 2)) } : {}),
  ...(wind !== 0 ? { crosswindMs: wind } : {}), cases
}, null, 2) + '\n');
