import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {designData,evaluateDesign,optimizeTrainer} from '../dist/flight-designs.js';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url)));
const baseline=read('./fixtures/legacy-trainer-v1.json');
const catalog=read('../dist/aircraft-data/trainer-designs-v1.json');
function compare(actual,expected,path='run'){
  if(typeof expected==='number'){
    const {absolute,relative}=baseline.numericTolerance;
    assert.ok(Number.isFinite(actual)&&Math.abs(actual-expected)<=absolute+relative*Math.abs(expected),`${path}: ${actual} != ${expected}`);
  }else if(expected&&typeof expected==='object'){
    assert.deepEqual(Object.keys(actual).sort(),Object.keys(expected).sort(),path+' keys');
    for(const key of Object.keys(expected))compare(actual[key],expected[key],`${path}.${key}`);
  }else assert.equal(actual,expected,path);
}
const json=value=>JSON.parse(JSON.stringify(value));
test('stage 1A: the legacy design lab retains its frozen HTML and simulation assets',()=>{
  // Airfoil Lab and Wing Fundamentals use independent pages and calculators.
  const aerodynamicsLabFiles = new Set([
    'dist/airfoil-data.js', 'dist/airfoil-experiments.js', 'dist/airfoils.css', 'dist/airfoils.html',
    'dist/airfoils.js', 'dist/app.js', 'dist/index.html', 'dist/physics.js'
  ]);
  for(const [path,expected] of Object.entries(baseline.sourceSha256)){
    // The shared worker and Firebase adapter can change without changing legacy flight calculations.
    if (path==='dist/sw.js' || path==='dist/firebase-client.js' || aerodynamicsLabFiles.has(path)) continue;
    const current = path==='dist/flight.html' ? 'dist/flight-design-lab.html' : path;
    assert.equal(createHash('sha256').update(readFileSync(new URL('../'+current,import.meta.url))).digest('hex'),expected,current);
  }
});
test('stage 1A: all 27 default rankings and both full traces in seven conditions reproduce the baseline',()=>{
  compare(json(optimizeTrainer(catalog,baseline.optimization.conditions)),baseline.optimization,'optimization');
  for(const scenario of baseline.scenarios)for(const expected of scenario.runs){
    compare(json(evaluateDesign(designData(catalog,expected.designId),scenario.conditions)),expected,`${scenario.id}/${expected.designId}`);
  }
});
