import test from 'node:test';
import assert from 'node:assert/strict';
import {air,trainer,environment,controls,state} from './helpers/ground-cases.mjs';
import {lowSpeedAirLoads,createLowSpeedAir} from '../simulation/runtime/low-speed-air.js';
import {trainerAerodynamicLoads} from '../simulation/runtime/trainer-3d.js';
import {bodyToWorld,quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
import {dot} from '../simulation/runtime/ground-math.js';
const near=(a,b,t=1e-10)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}, tolerance ${t}`);
const vec=(a,b,t=1e-10)=>a.forEach((x,i)=>near(x,b[i],t));
const loads=(s,e=environment,c=controls)=>lowSpeedAirLoads(air,s,e,c);
test('1D air: rest has exactly zero loads without inventing an airflow direction',()=>{
  const a=loads(state());vec(a.forceBodyN,[0,0,0]);vec(a.momentBodyNm,[0,0,0]);near(a.approximationPowerW,0);
  assert.equal(a.regime,'assumed-low-speed');assert.ok(Object.isFrozen(air.panels[0]));
});
test('1D air: forward, reverse, sideways and tiny airflow stay finite and dissipative',()=>{
  for(const velocity of [[3,0,0],[-3,0,0],[0,3,0],[0,0,3],[1e-14,-1e-14,0],[0,0,0]]){
    const a=loads(state({velocityWorldMs:velocity}));
    assert.ok([...a.forceBodyN,...a.momentBodyNm].every(Number.isFinite));
    assert.ok(dot(a.forceBodyN,velocity)<=1e-10);assert.ok(a.approximationPowerW<=1e-10);
  }
});
test('1D air: rotational local flow dissipates energy even with stationary CG',()=>{
  for(const omega of [[.4,0,0],[0,.4,0],[0,0,.4],[.2,-.3,.4]]){
    const a=loads(state({angularVelocityBodyRadS:omega}));
    assert.ok(dot(a.momentBodyNm,omega)<0);near(dot(a.momentBodyNm,omega),a.approximationPowerW);
  }
});
test('1D air: mixed motion power equals sum of local panel work with no spurious energy',()=>{
  for(let i=0;i<120;i++){
    const v=[3*Math.sin(i),2*Math.cos(i*.7),Math.sin(i*.3)],w=[.3*Math.cos(i),.2*Math.sin(i),.2*Math.cos(i*.5)];
    const a=loads(state({velocityWorldMs:v,angularVelocityBodyRadS:w}),environment,{elevatorDeg:-4,aileronDeg:2,rudderDeg:-3});
    const work=dot(a.forceBodyN,v)+dot(a.momentBodyNm,w);
    near(work,a.approximationPowerW,1e-9);assert.ok(work<=1e-10);
  }
});
test('1D air: correct lift, roll, pitch and yaw control signs at low forward speed',()=>{
  const s=state({velocityWorldMs:[4,0,0]}),base=loads(s);
  assert.ok(base.forceBodyN[0]<0&&base.forceBodyN[2]<0);
  assert.ok(loads(s,environment,{...controls,aileronDeg:2}).momentBodyNm[0]>base.momentBodyNm[0]);
  assert.ok(loads(s,environment,{...controls,rudderDeg:2}).momentBodyNm[2]>base.momentBodyNm[2]);
  assert.ok(loads(s,environment,{...controls,elevatorDeg:2}).momentBodyNm[1]<base.momentBodyNm[1]);
});
test('1D air: mirrored airflow, rates and lateral controls mirror loads',()=>{
  const a=loads(state({velocityWorldMs:[4,.4,.2],angularVelocityBodyRadS:[.1,.1,-.2]}),environment,{...controls,aileronDeg:2,rudderDeg:-1});
  const b=loads(state({velocityWorldMs:[4,-.4,.2],angularVelocityBodyRadS:[-.1,.1,.2]}),environment,{...controls,aileronDeg:-2,rudderDeg:1});
  vec(a.forceBodyN,[b.forceBodyN[0],-b.forceBodyN[1],b.forceBodyN[2]]);
  vec(a.momentBodyNm,[-b.momentBodyNm[0],b.momentBodyNm[1],-b.momentBodyNm[2]]);
});
test('1D air: wind subtraction, arbitrary orientation and density scaling are consistent',()=>{
  const v=[4,.2,.1],q=quaternionFromEuler(.3,-.2,.8),wind=[2,-1,.3];
  const a=loads(state({velocityWorldMs:v}));
  const b=loads(state({orientationBodyToWorld:q,velocityWorldMs:bodyToWorld(q,v).map((x,i)=>x+wind[i])}),{...environment,windWorldMs:wind});
  vec(a.forceBodyN,b.forceBodyN);vec(a.momentBodyNm,b.momentBodyNm);
  const c=loads(state({velocityWorldMs:v}),{...environment,densityKgM3:2.45});vec(c.forceBodyN,a.forceBodyN.map(x=>2*x));
});
test('1D air: blend endpoints are continuous and higher-speed AeroSandbox loads are untouched',()=>{
  for(const speed of [8,10]){
    const a=loads(state({velocityWorldMs:[speed-1e-6,0,0]})),b=loads(state({velocityWorldMs:[speed+1e-6,0,0]}));
    vec(a.forceBodyN,b.forceBodyN,1e-4);vec(a.momentBodyNm,b.momentBodyNm,1e-4);
  }
  for(const speed of [10,15,25]){
    const s=state({velocityWorldMs:[speed,0,0]}),a=loads(s),b=trainerAerodynamicLoads(trainer,s,environment,controls);
    assert.deepEqual(a.forceBodyN,b.forceBodyN);assert.deepEqual(a.momentBodyNm,b.momentBodyNm);assert.equal(a.regime,'aerosandbox');
  }
});
test('1D air: invalid controls, environments and unsupported blend conditions fail explicitly',()=>{
  assert.throws(()=>createLowSpeedAir({}));
  assert.throws(()=>loads(state(),{...environment,densityKgM3:NaN}));
  assert.throws(()=>loads(state(),environment,{...controls,aileronDeg:5}));
  assert.throws(()=>loads(state({angularVelocityBodyRadS:[0,30,0]})),/local airflow/);
  assert.throws(()=>loads(state({velocityWorldMs:[0,9,0]})),/Reverse|alphaDeg|betaDeg/);
  assert.throws(()=>loads(state({velocityWorldMs:[9,0,0]}),{...environment,dynamicViscosityPaS:.01}),/reynolds/);
  assert.throws(()=>loads(state({velocityWorldMs:[9,0,0],angularVelocityBodyRadS:[0,1,0]})),/qHat/);
});
