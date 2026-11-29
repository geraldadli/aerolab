import test from 'node:test';
import assert from 'node:assert/strict';
import {returnToPathCommand,PATH_GUIDANCE} from '../simulation/runtime/path-guidance.js';
import {assessPathRecovery,PATH_RECOVERY_GATES} from '../simulation/runtime/path-recovery.js';
import {createCalmClimb} from '../simulation/runtime/calm-climb.js';
import {quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
import {calibrated} from './helpers/calibration-cases.mjs';
import {state} from './helpers/ground-cases.mjs';
const body={inertiaBodyKgM2:[[2,0,-.3],[0,3,0],[-.3,0,4]]};
const command={requested:{aileronDeg:.1,rudderDeg:.2,elevatorDeg:1,throttle:.3},targetAeroMomentBodyNm:[.1,.2,.3]};
const guide=s=>returnToPathCommand(body,9.80665,4,s,command);
test('path guidance: steer toward a declared fixed centreline, with mirrored signs',()=>{
  for(const [y,vy] of [[.1,0],[0,.05],[.1,.05]]){
    const right=guide(state({positionWorldM:[0,y,-20],velocityWorldMs:[15,vy,-1]}));
    const left=guide(state({positionWorldM:[0,-y,-20],velocityWorldMs:[15,-vy,-1]}));
    assert.ok(right.pathGuidance.bankTargetDeg<0);assert.equal(right.pathGuidance.bankTargetDeg,-left.pathGuidance.bankTargetDeg);
  }
});
test('path guidance: bank and roll-rate feedback brake developing turns',()=>{
  assert.ok(guide(state({orientationBodyToWorld:quaternionFromEuler(.01,0,0)})).pathGuidance.bankTargetDeg<0);
  assert.ok(guide(state({angularVelocityBodyRadS:[.01,0,0]})).pathGuidance.bankTargetDeg<0);
});
test('path guidance: bounded targets use the full inertia column without editing pitch, throttle or state',()=>{
  const s=state({positionWorldM:[0,20,-20]}),saved=JSON.stringify({s,command});const r=guide(s);
  assert.equal(r.pathGuidance.bankTargetDeg,-2);assert.equal(r.pathGuidance.limited,true);
  const a=-2*Math.PI/180*4;
  for(let i=0;i<3;i++)assert.ok(Math.abs(r.targetAeroMomentBodyNm[i]-command.targetAeroMomentBodyNm[i]-body.inertiaBodyKgM2[i][0]*a)<1e-12);
  assert.deepEqual(r.requested,command.requested);assert.equal(JSON.stringify({s,command}),saved);
});
test('path guidance: zero error is neutral; result does not depend on pulse timing or position along runway',()=>{
  const s=state({positionWorldM:[10,0,-20],velocityWorldMs:[15,0,-1]});
  assert.deepEqual(guide(s).targetAeroMomentBodyNm,command.targetAeroMomentBodyNm);
  assert.deepEqual(guide(s),guide({...s,timeS:9,positionWorldM:[200,0,-20]}));
  assert.ok(Object.isFrozen(PATH_GUIDANCE));
});
test('path guidance: invalid states and incompatible controller selections reject',()=>{
  assert.throws(()=>guide(state({velocityWorldMs:[15,NaN,0]})));
  assert.throws(()=>returnToPathCommand(body,0,4,state(),command));
  assert.throws(()=>createCalmClimb(calibrated,{returnToPath:'yes'}));
  assert.throws(()=>createCalmClimb(calibrated,{lateralAllocation:'legacy',returnToPath:true}));
  assert.equal(createCalmClimb(calibrated,{returnToPath:false}).version,'trainer-calm-climb-2');
  assert.equal(createCalmClimb(calibrated,{lateralAllocation:'legacy'}).version,'trainer-calm-climb-1');
});
const fixture=fn=>{
  const trace=Array.from({length:801},(_,i)=>{const timeS=7+i*.01,[y,vy]=fn(timeS);return {timeS,state:{timeS,positionWorldM:[100,y,-20],velocityWorldMs:[15,vy,-1]}};});
  return {ok:true,fullyCalibrated:true,disturbance:{endS:7},trace,state:trace.at(-1).state};
};
test('path gates: position and sideways speed must both settle continuously',()=>{
  const pass=fixture(t=>t<11?[.2,.1]:[.03,.01]),r=assessPathRecovery(pass);
  assert.ok(r.accepted);assert.equal(r.settleTimeS,4);assert.equal(r.holdS,4);
  assert.equal(assessPathRecovery(fixture(()=>[0,.1])).accepted,false);
  assert.equal(assessPathRecovery(fixture(()=>[.2,0])).accepted,false);
  assert.ok(Object.isFrozen(PATH_RECOVERY_GATES));
});
test('path gates: brief crossings, late return and unsupported runs cannot pass',()=>{
  assert.equal(assessPathRecovery(fixture(t=>[t<12?0:.2,0])).accepted,false);
  assert.equal(assessPathRecovery(fixture(t=>[t<13.5?.2:0,0])).accepted,false);
  const r=fixture(()=>[0,0]);r.ok=false;assert.equal(assessPathRecovery(r).accepted,false);
  r.ok=true;r.fullyCalibrated=false;assert.equal(assessPathRecovery(r).accepted,false);
});
test('path gates: incomplete, missing and nonfinite observations reject',()=>{
  for(const mutate of [r=>r.trace.pop(),r=>r.trace.splice(100,1),r=>r.trace[100].state.positionWorldM[1]=NaN,r=>r.trace.splice(0,10)]){
    const r=fixture(()=>[0,0]);mutate(r);assert.equal(assessPathRecovery(r).accepted,false);
  }
});
