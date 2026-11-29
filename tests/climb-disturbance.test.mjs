import test from 'node:test';
import assert from 'node:assert/strict';
import {createClimbDisturbance,disturbanceMomentBodyNm,disturbanceImpulseBodyNms} from '../simulation/runtime/climb-disturbance.js';
import {createRigidBody,createState,stepRigidBody} from '../simulation/runtime/rigid-body.js';
const body=createRigidBody({massKg:2,inertiaBodyKgM2:[[2,0,0],[0,3,0],[0,0,4]]}),near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}`);
test('disturbance: six signed smooth pulses have declared endpoints, peaks and analytical impulse',()=>{
  for(const [i,axis] of ['roll','pitch','yaw'].entries())for(const sign of [-1,1]){
    const p=createClimbDisturbance(body,{axis,sign}),peak=body.inertiaBodyKgM2[i][i]*.5*sign;
    assert.deepEqual(disturbanceMomentBodyNm(p,6.5),[0,0,0]);assert.deepEqual(disturbanceMomentBodyNm(p,7),[0,0,0]);
    near(disturbanceMomentBodyNm(p,6.75)[i],peak);near(disturbanceImpulseBodyNms(p,7)[i],peak*.25);
    near(disturbanceImpulseBodyNms(p,6.75)[i],peak*.125);assert.ok(Object.isFrozen(p.peakMomentBodyNm));
  }
});
test('disturbance: free-body response matches the independent pulse integral without prescribed pose',()=>{
  const pulse=createClimbDisturbance(body,{axis:'pitch',sign:1});
  let s=createState({timeS:6.5,positionWorldM:[0,0,-10],velocityWorldMs:[0,0,0],orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0]});
  for(let i=0;i<500;i++)s=stepRigidBody(body,s,.001,stage=>({forceBodyN:[0,0,0],forceWorldN:[0,0,0],momentBodyNm:disturbanceMomentBodyNm(pulse,stage.timeS)}));
  near(s.angularVelocityBodyRadS[1],.125,1e-10);near(s.angularVelocityBodyRadS[0],0);near(s.angularVelocityBodyRadS[2],0);
  // Symmetric pulse: integrated angle at its end = (duration/2)*final rate.
  near(2*Math.atan2(s.orientationBodyToWorld[2],s.orientationBodyToWorld[0]),.03125,1e-10);
  assert.deepEqual(s.positionWorldM,[0,0,-10]);
});
test('disturbance: invalid axes, magnitudes, timing and nonfinite values reject',()=>{
  for(const input of [{axis:'wind',sign:1},{axis:'roll',sign:0},{axis:'roll',sign:1,startS:2},{axis:'roll',sign:1,durationS:0},{axis:'yaw',sign:1,peakAngularAccelerationRadS2:NaN},{axis:'yaw',sign:1,unknown:2}])assert.throws(()=>createClimbDisturbance(body,input));
  assert.throws(()=>disturbanceMomentBodyNm(null,NaN));assert.deepEqual(disturbanceMomentBodyNm(null,8),[0,0,0]);
});
