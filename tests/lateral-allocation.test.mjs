import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {solveLateralMoments,refineClimbLateralCommand,ALLOCATION_TOLERANCE_NM} from '../simulation/runtime/lateral-allocation.js';
import {calibrated} from './helpers/calibration-cases.mjs';
import {environment} from './helpers/ground-cases.mjs';
import {calibratedAirLoads} from '../simulation/runtime/calibrated-air.js';
import {createCalmClimb} from '../simulation/runtime/calm-climb.js';
const fixtures=JSON.parse(readFileSync(new URL('./fixtures/lateral-allocation-cases.json',import.meta.url)));

test('allocation: recover known nonlinear coupled roots of both signs',()=>{
  const moments=(a,r)=>[a+.2*r+.03*a*a,r-.1*a+.04*r*r];
  for(const root of [[.8,-1.2],[-.8,1.2],[4,-4],[-4,4]]){
    const result=solveLateralMoments(moments,moments(...root),[0,0]);
    assert.ok(Math.abs(result.aileronDeg-root[0])<1e-6);
    assert.ok(Math.abs(result.rudderDeg-root[1])<1e-6);
    assert.ok(Math.hypot(...result.residualNm)<=ALLOCATION_TOLERANCE_NM);
  }
});
test('allocation: bounded evaluations and explicit failure for unreachable or singular targets',()=>{
  const bounded=(a,r)=>{assert.ok(Math.abs(a)<=4&&Math.abs(r)<=4);return [a,r];};
  assert.throws(()=>solveLateralMoments(bounded,[5,0],[20,0]),/not reachable/);
  assert.throws(()=>solveLateralMoments(()=>[0,0],[1,1],[0,0]),/authority/);
  assert.throws(()=>solveLateralMoments(()=>[NaN,0],[1,1],[0,0]),/Nonfinite/);
  assert.throws(()=>solveLateralMoments(bounded,[NaN,0],[0,0]),/Finite/);
});
test('allocation: preserve input and return immediately for a satisfied target',()=>{
  const seed=[1,-1],target=[1,-1],r=solveLateralMoments((a,b)=>[a,b],target,seed);
  assert.equal(r.iterations,0);assert.deepEqual(seed,[1,-1]);assert.deepEqual(target,[1,-1]);
});
for(const fixture of fixtures.cases)test(`allocation: frozen ${fixture.id} reproduces and removes moment mismatch`,()=>{
  const {state,actuators,command}=fixture,original=JSON.stringify(fixture);
  const fixed=refineClimbLateralCommand(calibrated,state,environment,actuators,command);
  const actual=calibratedAirLoads(calibrated.air,state,environment,{...actuators,...fixed.requested});
  assert.ok(Math.hypot(...[0,2].map(i=>actual.momentBodyNm[i]-command.targetAeroMomentBodyNm[i]))<=ALLOCATION_TOLERANCE_NM);
  assert.deepEqual(fixed.targetAeroMomentBodyNm,command.targetAeroMomentBodyNm);
  assert.equal(fixed.requested.elevatorDeg,command.requested.elevatorDeg);
  assert.equal(fixed.requested.throttle,command.requested.throttle);
  assert.equal(JSON.stringify(fixture),original);
  if(fixture.id==='roll-positive-10')assert.ok(Math.abs(fixed.lateralAllocation.initialResidualNm[1])>.006);
});
test('allocation: legacy selection preserves gains, mission and takeoff model',()=>{
  const modern=createCalmClimb(calibrated),legacy=createCalmClimb(calibrated,{lateralAllocation:'legacy'});
  assert.deepEqual(modern.takeoff,legacy.takeoff);assert.deepEqual(modern.mission,legacy.mission);
  const gains=({lateralAllocation,allocationVersion,...rest})=>rest;
  assert.deepEqual(gains(modern.controller),gains(legacy.controller));
  assert.throws(()=>createCalmClimb(calibrated,{lateralAllocation:'unsupported'}),/Unsupported/);
});
