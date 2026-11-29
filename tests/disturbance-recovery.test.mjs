import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {assessDisturbanceRecovery,compareRecoverySamples} from '../simulation/runtime/disturbance-recovery.js';
import {createClimbDisturbance} from '../simulation/runtime/climb-disturbance.js';
import {quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
const saved=JSON.parse(readFileSync(new URL('../docs/flight-climb-verification.json',import.meta.url))).runs[0];
// Analytic fixtures isolate the acceptance logic. They do not claim new flights.
const pulse=createClimbDisturbance({inertiaBodyKgM2:[[1,0,0],[0,1,0],[0,0,1]]},{axis:'roll',sign:1});
function fixture(errorAt,options={}){
  const last=saved.trace.at(-1),rows=Array.from({length:851},(_,i)=>{
    const timeS=6.5+i*.01,error=errorAt(timeS),state={...last.state,timeS,positionWorldM:[100+(timeS-6.5)*15,0,-20],orientationBodyToWorld:quaternionFromEuler(error*Math.PI/180,0,0),angularVelocityBodyRadS:[0,0,0]};
    return {...last,state,timeS,bankDeg:error,pitchDeg:0,headingDeg:0,gammaDeg:6,airspeedMs:15,actuators:{...last.actuators},actuatorStatus:{saturated:{},rateLimited:{}}};
  });
  return {...saved,ok:true,trace:rows,state:rows.at(-1).state,disturbance:pulse,observationEndS:15,...options};
}
test('recovery gates: persistent decay passes, a brief in-band crossing followed by regrowth fails',()=>{
  const reference=fixture(()=>0),decay=fixture(t=>t<7?1:Math.exp(-(t-7)*2)),r=assessDisturbanceRecovery(reference,decay);
  assert.ok(r.accepted,r.reasons.join(';'));assert.ok(r.settleTimeS<1);assert.ok(r.holdS>7);
  const regrowth=fixture(t=>t<7?1:t<10?0:.3);assert.equal(assessDisturbanceRecovery(reference,regrowth).recovered,false);
});
test('recovery gates: truncated observation, absent excitation and saturation cannot pass',()=>{
  const reference=fixture(()=>0),same=fixture(()=>0);assert.equal(assessDisturbanceRecovery(reference,same).accepted,false);
  const short=fixture(t=>t<7?1:0);short.trace=short.trace.slice(0,300);short.state=short.trace.at(-1).state;
  assert.equal(assessDisturbanceRecovery(reference,short).completed,false);
  const saturated=fixture(t=>t<7?1:0);saturated.trace[100].actuatorStatus.saturated={aileronDeg:true};assert.equal(assessDisturbanceRecovery(reference,saturated).accepted,false);
});
test('recovery comparison: quaternion signs are equivalent and position offsets remain visible',()=>{
  const reference=fixture(()=>0),run=fixture(()=>0);
  for(const row of run.trace){row.state.orientationBodyToWorld=row.state.orientationBodyToWorld.map(v=>-v);row.state.positionWorldM[1]+=.5;}
  const errors=compareRecoverySamples(reference,run);assert.ok(errors.every(r=>r.attitudeErrorNormDeg===0));assert.equal(errors.at(-1).positionErrorWorldM[1],.5);
});
test('recovery comparison: missing matched samples reject instead of extrapolating a reference',()=>{
  const reference=fixture(()=>0),run=fixture(()=>0);reference.trace.splice(100,1);assert.throws(()=>compareRecoverySamples(reference,run),/matched reference/);
});
