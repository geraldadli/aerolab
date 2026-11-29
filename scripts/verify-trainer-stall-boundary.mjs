// Replay a short vertical gust in the existing power-off SD7037 flight model.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';
import { preparePayloadRuntime } from './stage-trainer-payload.mjs';

const [directory, output] = process.argv.slice(2);
if (!directory || !output) throw new Error('Provide the archived trainer data directory and JSON output path.');
const hash = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const read = file => JSON.parse(readFileSync(file, 'utf8'));
const checkpoint = read(new URL('../docs/trainer-sd7037-controlled-takeoff.json', import.meta.url));
const studyPath = new URL('../docs/trainer-whole-aircraft-stall.json', import.meta.url);
const study = read(studyPath);
const replayPath = path.join(directory, 'nov29-calm.json');
assert.equal(hash(replayPath), study.payloadReplaySha256);
const [saved] = read(replayPath).cases;
const highPath = path.join(directory, checkpoint.input.candidateId, 'high.json');
const lowPath = path.join(directory, checkpoint.input.candidateId, 'low.json');
assert.equal(hash(highPath), checkpoint.input.tables.high.tableSha256);
assert.equal(hash(lowPath), checkpoint.input.tables.low.tableSha256);
const runtime = preparePayloadRuntime(directory, checkpoint.controllers);
const load = module => import(pathToFileURL(path.join(runtime, module + '.js')).href);
const [{ createTrainer3D, withTrainerPayload }, { createCalibratedAir, calibratedAirLoads },
  { createState, quaternionFromEuler, stepRigidBody }, { ACTUATOR_LIMITS }] = await Promise.all([
  'trainer-3d', 'calibrated-air', 'rigid-body', 'flight-actuators'
].map(load));
const trainer = withTrainerPayload(createTrainer3D(read(highPath)), saved.mass);
const air = createCalibratedAir(trainer, read(lowPath));
const limits = trainer.data.limits.alphaDeg;
assert.deepEqual(limits, [-4, 8]);
const angleDeg = 6;
const speedMs = 12;
const elevatorDeg = study.sweeps.find(caseStudy => caseStudy.airspeedMs === speedMs).rows
  .find(row => row.aircraftAngleDeg === angleDeg).pitchBalanced.elevatorDeg;
assert.ok(elevatorDeg >= ACTUATOR_LIMITS.elevatorDeg.min && elevatorDeg <= ACTUATOR_LIMITS.elevatorDeg.max);
const controls = { elevatorDeg, aileronDeg: 0, rudderDeg: 0 };
const initial = createState({ timeS: 0, positionWorldM: [0, 0, -30], velocityWorldMs: [speedMs, 0, 0],
  orientationBodyToWorld: quaternionFromEuler(0, angleDeg * Math.PI / 180, 0), angularVelocityBodyRadS: [0, 0, 0] });
const durationS = .16;

function verifyGust(peakVerticalWindMs, endS, stepS) {
  let state = initial;
  let outside = null;
  const airflow = [];
  function loads(stage) {
    const gust = stage.timeS < durationS ? peakVerticalWindMs * Math.sin(Math.PI * stage.timeS / durationS) ** 2 : 0;
    const environment = { densityKgM3: 1.225, dynamicViscosityPaS: 1.789e-5, windWorldMs: [0, 0, -gust] };
    try {
      return calibratedAirLoads(air, stage, environment, controls);
    } catch (error) {
      const match = /^([a-zA-Z]+) ([-+0-9.eE]+) outside supported/.exec(error.message);
      if (!(error instanceof RangeError) || !match || !trainer.data.limits[match[1]]) throw error;
      outside = { status: 'outside-aerodynamic-table', timeS: stage.timeS, parameter: match[1], attemptedValue: Number(match[2]),
        bounds: trainer.data.limits[match[1]], reason: error.message };
      throw error;
    }
  }
  const record = result => airflow.push({ timeS: state.timeS, airspeedMs: result.airspeedMs, angleDeg: result.conditions.alphaDeg,
    normalizedPitchRate: result.conditions.qHat });
  record(loads(state));
  for (let i = 0; i < Math.round(endS / stepS); i++) {
    try {
      const next = stepRigidBody(trainer.body, state, stepS, stage => {
        const result = loads(stage);
        assert.equal(result.calibrationWeight, 1);
        return { forceBodyN: result.forceBodyN, momentBodyNm: result.momentBodyNm,
          forceWorldN: [0, 0, 9.80665 * trainer.body.massKg] };
      });
      const result = loads(next);
      state = next;
      record(result);
    } catch (error) {
      if (!outside) throw error;
      break;
    }
  }
  assert.ok(airflow.every(sample => sample.angleDeg >= limits[0] && sample.angleDeg <= limits[1]));
  const last = airflow.at(-1);
  if (outside) {
    assert.ok(outside.attemptedValue < outside.bounds[0] || outside.attemptedValue > outside.bounds[1]);
    assert.ok(last.timeS <= outside.timeS && outside.timeS <= last.timeS + stepS + 1e-8);
  } else {
    assert.ok(Math.abs(last.timeS - endS) < 1e-8);
  }
  return { peakVerticalWindMs, endS, stepS, outcome: outside?.status ?? 'supported-through-end', outside,
    maxAcceptedAngleDeg: Math.max(...airflow.map(sample => sample.angleDeg)), lastAccepted: last, airflow };
}

const steps = [.0025, .00125];
const low = steps.map(step => verifyGust(.25, .08, step));
const extended = steps.map(step => verifyGust(.25, .3, step));
const high = steps.map(step => verifyGust(2.5, .16, step));
assert.ok(low.every(row => row.outcome === 'supported-through-end'), JSON.stringify(low.map(row => row.outside)));
for (const [pair, parameter] of [[extended, 'qHat'], [high, 'alphaDeg']]) {
  assert.ok(pair.every(row => row.outside?.parameter === parameter), JSON.stringify(pair.map(row => row.outside)));
  assert.ok(Math.abs(pair[0].outside.timeS - pair[1].outside.timeS) <= steps[0] + 1e-8);
}
writeFileSync(output, JSON.stringify({ methodSha256: hash(new URL(import.meta.url)), studySha256: hash(studyPath),
  input: checkpoint.input, angleDeg, speedMs, elevatorDeg, durationS, steps, limits, cases: [...low, ...extended, ...high] }, null, 2) + '\n');
console.log('Verified the supported gust and both aerodynamic-table stop conditions at both time steps.');
