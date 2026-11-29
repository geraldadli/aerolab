// Compare the original and replacement main-wing profiles on the same solver.
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { Worker } from 'node:worker_threads';
import { prepare, refinementLimits } from './run-trainer-span-search.mjs';

const [originalDirectory, trialDirectory, output, freshBaselineReport] = process.argv.slice(2);
if (!originalDirectory || !trialDirectory || !output) {
  throw new Error('Usage: node scripts/verify-trainer-airfoil-trial.mjs <span search directory> <airfoil trial directory> <report.json> [fresh baseline report]');
}
const read = file => JSON.parse(readFileSync(file, 'utf8'));
const digest = file => createHash('sha256').update(readFileSync(file)).digest('hex');
const ranking = read(new URL('../docs/trainer-climb-limit-ranking.json', import.meta.url));
const input = read(path.join(trialDirectory, 'airfoil-input.json'));
const original = ranking.candidates.find(({ id }) => id === 's215-c875');
assert.equal(input.candidateId, original.id);
assert.equal(input.mainWing, 'SD7037');
assert.equal(input.coordinateSha256, digest(path.join(trialDirectory, 'sd7037.dat')));
assert.equal(input.generatorSha256, digest(new URL('../simulation/generate_trainer_airfoil_trial.py', import.meta.url)));
assert.deepEqual(refinementLimits, ranking.refinementLimits);
assert.equal(refinementLimits.clearanceDistanceM, .05);
assert.ok(input.aerodynamicSha256.every((hash, i) => hash !== original.coefficientsSha256[i]));

const runtime = prepare(path.resolve(trialDirectory), true);
function runWind(directory, previousCoefficientHashes, trialWind) {
  return new Promise((resolve, reject) => {
    const worker = new Worker(new URL('./run-trainer-span-search.mjs', import.meta.url), {
      workerData: { runtime, directory: path.resolve(directory), id: original.id,
        extended: true, stabilizeClimbLimit: true, previousCoefficientHashes, airfoilTrial: true, trialWind }
    });
    worker.once('message', resolve);
    worker.once('error', reject);
    worker.once('exit', code => { if (code !== 0) reject(new Error(`Trial worker exited with code ${code}.`)); });
  });
}
async function run(directory, hashes) {
  const results = await Promise.all(ranking.winds.map(wind => runWind(directory, hashes, wind)));
  return { ...results[0], cases: results.flatMap(result => result.cases),
    refinement: results.flatMap(result => result.refinement) };
}
const [baseline, trial] = await Promise.all([
  freshBaselineReport ? read(freshBaselineReport) : run(originalDirectory, original.coefficientsSha256),
  run(trialDirectory, input.aerodynamicSha256)
]);
assert.deepEqual(baseline.coefficientsSha256, original.coefficientsSha256);
assert.equal(baseline.cases.length, ranking.winds.length);
assert.equal(trial.cases.length, ranking.winds.length);
assert.deepEqual(trial.model, baseline.model, 'The trial must preserve mass, inertia, planform, controls and propulsion rating');
const metrics = ['liftoffDistanceM', 'distanceTo15mM', 'energyTo15mWh', 'obstacleMarginM'];
const checkBaseline = (observed, recorded) => {
  assert.equal(observed.wind, recorded.wind);
  assert.equal(observed.accepted, recorded.accepted);
  assert.deepEqual(observed.integration, recorded.integration);
  for (const key of metrics) {
    assert.ok(Math.abs(observed[key] - recorded[key]) < 1e-8, `Baseline changed: ${key} in wind ${observed.wind}.`);
  }
};
const differences = baseline.cases.map((coarse, i) => {
  const compareRuns = (before, after) => Object.fromEntries(metrics.map(key =>
    [key, Number.isFinite(before[key]) && Number.isFinite(after[key]) ? after[key] - before[key] : null]));
  const before = baseline.refinement[i].finer;
  const after = trial.refinement[i].finer;
  checkBaseline(coarse, original.cases[i]);
  checkBaseline(before, original.refinement[i].finer);
  assert.deepEqual(trial.cases[i].envelope, coarse.envelope);
  assert.deepEqual(after.envelope, before.envelope);
  return { wind: coarse.wind, standardStep: compareRuns(coarse, trial.cases[i]), halfStep: compareRuns(before, after) };
});

writeFileSync(output, JSON.stringify({
  schemaVersion: 1, study: 'trainer-sd7037-airfoil-trial', reference: 'trainer-climb-limit-ranking.json',
  profileSource: 'https://m-selig.ae.illinois.edu/ads/coord/sd7037.dat',
  modelSource: 'https://github.com/peterdsharpe/AeroSandbox',
  refinementLimits, input, baseline, trial, differences
}, null, 2) + '\n');
console.log(JSON.stringify({ differences, baselineRefinement: baseline.refinement.map(row => row.comparison.passed),
  trialRefinement: trial.refinement.map(row => row.comparison.passed), output }, null, 2));
