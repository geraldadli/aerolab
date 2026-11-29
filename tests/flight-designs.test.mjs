import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {designData,evaluateDesign,optimizeTrainer,testConditions,CASES} from '../dist/flight-designs.js';
import {DEFAULTS,coefficients,experiment} from '../dist/flight-physics.js';
const read=path=>JSON.parse(readFileSync(new URL(path,import.meta.url)));
const catalog=read('../dist/aircraft-data/trainer-designs-v1.json');
const base=read('../dist/aircraft-data/trainer-v1.json');
const refs=read('./fixtures/trainer-design-reference.json');
const near=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<tol,`${a} != ${b}`);

test('27 candidates retain mass balance, battery energy, source provenance and an unchanged original',()=>{
  assert.equal(catalog.candidates.length,27);assert.equal(new Set(catalog.candidates.map(c=>c.id)).size,27);
  const source=readFileSync(new URL('../simulation/generate_designs.py',import.meta.url));
  assert.equal(catalog.provenance.designSourceSha256,createHash('sha256').update(source).digest('hex'));
  assert.equal(source.toString(),readFileSync(new URL('../dist/aircraft-data/generate_designs.py',import.meta.url),'utf8'));
  for(const candidate of catalog.candidates){
    const m=candidate.model;
    near(m.components.reduce((s,p)=>s+p.mass,0),m.emptyMassKg);
    near(m.components.reduce((s,p)=>s+p.mass*p.x,0)/m.emptyMassKg,m.cgM[0]);
    near(m.components.reduce((s,p)=>s+p.mass*p.z,0)/m.emptyMassKg,m.cgM[2]);
    assert.equal(m.batteryWh,74);assert.ok(m.batteryPlacementOK);assert.ok(m.pitchInertiaKgM2>0);
  }
  const original=designData(catalog,'original');
  for(const key of ['emptyMassKg','wingAreaM2','spanM','chordM','pitchInertiaKgM2','maxElectricalPowerW'])near(original.model[key],base.model[key]);
  assert.deepEqual(original.coefficients,base.coefficients);
  assert.equal(CASES.find(c=>c.id==='feather-glide').available,false);
});

test('each changed geometry agrees with independently generated off-grid AeroSandbox points',()=>{
  for(const ref of refs){
    const candidate=catalog.candidates.find(c=>c.geometryId===ref.geometryId);
    const data=designData(catalog,candidate.id),value=coefficients(data,ref.reynolds,ref.alphaDeg,ref.elevatorDeg);
    near(value.CL,ref.CL,.012);near(value.CD-data.model.gearDragCoefficient,ref.CD,.0015);near(value.Cm,ref.Cm,.003);
  }
});

test('optimizer selects the shortest eligible takeoff and improves on the original without changing conditions',()=>{
  const result=optimizeTrainer(catalog,DEFAULTS);
  assert.ok(result.feasible);assert.equal(result.evaluations.length,27);
  const selected=result.evaluations.find(e=>e.id===result.selectedId);
  assert.ok(result.evaluations.filter(e=>e.passes).every(e=>e.distanceM>=selected.distanceM));
  assert.ok(selected.distanceM<result.evaluations.find(e=>e.id==='original').distanceM);
  const run=evaluateDesign(designData(catalog,result.selectedId),DEFAULTS);
  assert.deepEqual(run.conditions,DEFAULTS);assert.ok(run.assessment.checks.every(c=>c.ok));
  assert.equal(run.takeoff.trace.at(-1).heightM,15);
});

test('a short trajectory is rejected when payload exceeds wing bending strength',()=>{
  const run=evaluateDesign(designData(catalog,'original'),{...DEFAULTS,payloadKg:1.2});
  assert.ok(run.takeoff.ok&&run.takeoff.fitsDistance);
  assert.equal(run.assessment.passes,false);assert.equal(run.assessment.state,'bad');
  assert.equal(run.assessment.checks.find(c=>c.name==='Wing strength').ok,false);
});

test('impossible distance or unsupported balance never reports an optimized feasible design',()=>{
  const short=optimizeTrainer(catalog,{...DEFAULTS,availableDistanceM:20});
  assert.equal(short.feasible,false);assert.equal(short.feasibleCount,0);
  assert.ok(short.evaluations.every(e=>!e.passes));
  const slow=optimizeTrainer(catalog,{...DEFAULTS,airspeedMs:8,payloadKg:1.2,temperatureC:40,altitudeM:3000});
  assert.equal(slow.feasible,false);assert.ok(slow.message.includes('No design'));
});

test('scenario sweep tests a fixed design, preserves unrelated inputs and returns explicit failures',()=>{
  const result=optimizeTrainer(catalog,DEFAULTS),input={...DEFAULTS,headwindMs:2,payloadKg:.3};
  const before=JSON.stringify(input),rows=testConditions(catalog,result.selectedId,input);
  assert.equal(rows.length,7);assert.equal(JSON.stringify(input),before);
  assert.deepEqual(rows[0].conditions,input);
  assert.deepEqual(rows.find(r=>r.id==='hot').conditions,{...input,temperatureC:40});
  assert.deepEqual(rows.find(r=>r.id==='tailwind').conditions,{...input,headwindMs:-4});
  for(const row of rows){
    const direct=evaluateDesign(designData(catalog,result.selectedId),row.conditions);
    assert.equal(row.optimized.distanceM,direct.takeoff.distanceM??null);
    assert.equal(row.optimized.assessment.state,direct.assessment.state);
  }
});

test('selected designs remain within one percent at half the integration time step',()=>{
  for(const c of [DEFAULTS,{...DEFAULTS,temperatureC:40,altitudeM:2500,headwindMs:-4,payloadKg:.4}]){
    const selected=designData(catalog,optimizeTrainer(catalog,c).selectedId);
    const a=evaluateDesign(selected,c),b=experiment(selected,c,{dt:.005});
    assert.ok(a.takeoff.ok&&b.takeoff.ok);near(a.takeoff.distanceM/b.takeoff.distanceM,1,.01);
    assert.equal(a.takeoff.trace.at(-1).heightM,15);assert.equal(b.takeoff.trace.at(-1).heightM,15);
  }
});
