import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {createRigidBody,createState,stepRigidBody,rigidBodyDerivative,quaternionFromEuler,eulerFromQuaternion,
  bodyToWorld,worldToBody,normalizeQuaternion,quaternionMultiply,slerpQuaternion,geometryVectorToBody,geometryInertiaToBody,
  airRelativeVelocityBody,loadAtPoint,combineMassProperties} from '../simulation/runtime/rigid-body.js';
import {state,propagate,emptyLoads,norm,difference,orientationError,referenceErrors,convergence,conservation} from './helpers/rigid-body-cases.mjs';
const references=JSON.parse(readFileSync(new URL('./fixtures/rigid-body-reference-v1.json',import.meta.url)));
const near=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<=tol,`${a} != ${b} (tolerance ${tol})`);
const vec=(a,b,tol=1e-10)=>assert.ok(difference(a,b)<=tol,`${a} != ${b} (tolerance ${tol})`);
const identity=[1,0,0,0];
const sphere=()=>createRigidBody({massKg:2,inertiaBodyKgM2:[[.3,0,0],[0,.3,0],[0,0,.3]]});

test('1B: right-handed roll, pitch, heading and frame round trips have the documented signs',()=>{
  vec(bodyToWorld(quaternionFromEuler(Math.PI/2,0,0),[0,1,0]),[0,0,1]);
  vec(bodyToWorld(quaternionFromEuler(0,Math.PI/2,0),[1,0,0]),[0,0,-1]);
  vec(bodyToWorld(quaternionFromEuler(0,0,Math.PI/2),[1,0,0]),[0,1,0]);
  for(let i=0;i<40;i++){
    const q=quaternionFromEuler(i*.23,-.7+i*.03,-2+i*.13),v=[.2,-.7,.5];
    vec(worldToBody(q,bodyToWorld(q,v)),v);near(norm(bodyToWorld(q,v)),norm(v));
    near(orientationError(q,q.map(v=>-v)),0);
    const e=eulerFromQuaternion(q);near(orientationError(q,quaternionFromEuler(...e)),0);
  }
  vec(bodyToWorld(quaternionMultiply(quaternionFromEuler(0,0,.4),quaternionFromEuler(.3,0,0)),[0,1,0]),
    bodyToWorld(quaternionFromEuler(0,0,.4),bodyToWorld(quaternionFromEuler(.3,0,0),[0,1,0])));
});
test('1B: quaternion replay takes the short arc through heading wrap and handles opposite signs',()=>{
  const a=quaternionFromEuler(0,0,179*Math.PI/180),b=quaternionFromEuler(0,0,-179*Math.PI/180);
  vec(bodyToWorld(slerpQuaternion(a,b,.5),[1,0,0]),[-1,0,0]);
  near(orientationError(slerpQuaternion(a,a.map(v=>-v),.5),a),0);
  near(orientationError(slerpQuaternion(identity,b,0),identity),0);
  near(orientationError(slerpQuaternion(identity,b,1),b),0);
  assert.throws(()=>slerpQuaternion(a,b,1.1));assert.throws(()=>normalizeQuaternion([0,0,0,0]));
});
test('1B: geometry vectors and all tensor cross terms convert consistently',()=>{
  vec(geometryVectorToBody([1,2,3]),[-1,2,-3]);
  const a=[[.24,.012,-.018],[.012,.31,.009],[-.018,.009,.4]];
  assert.deepEqual(geometryInertiaToBody(a),[[.24,-.012,-.018],[-.012,.31,-.009],[-.018,-.009,.4]]);
  assert.deepEqual(geometryInertiaToBody(geometryInertiaToBody(a)),a);
});
test('1B: reject nonphysical, singular, asymmetric and ill-conditioned mass properties',()=>{
  for(const inertia of [[[1,0,0],[0,1,0],[0,0,3]],[[1,2,0],[2,1,0],[0,0,1]],
    [[0,0,0],[0,1,0],[0,0,1]],[[1e-12,0,0],[0,1,0],[0,0,1]],
    [[1,.1,0],[0,1,0],[0,0,1]],[[NaN,0,0],[0,1,0],[0,0,1]],[[2,1,0],[1,2,0],[0,0,1]]]){
    assert.throws(()=>createRigidBody({massKg:2,inertiaBodyKgM2:inertia}));
  }
  assert.throws(()=>createRigidBody({massKg:0,inertiaBodyKgM2:[[1,0,0],[0,1,0],[0,0,1]]}));
  // Valid thin planar inertia may satisfy the triangle inequality at equality.
  assert.ok(createRigidBody({massKg:2,inertiaBodyKgM2:[[1,0,0],[0,1,0],[0,0,2]]}));
});
test('1B: combine mass tensors using the parallel-axis theorem without changing caller data',()=>{
  const parts=[-1,1].map(s=>({massKg:2,cgBodyM:[s,2*s,3*s],inertiaBodyKgM2:[[.2,0,0],[0,.2,0],[0,0,.2]]}));
  const snapshot=JSON.stringify(parts),combined=combineMassProperties(parts);
  near(combined.massKg,4);vec(combined.cgBodyM,[0,0,0]);
  const expected=[[52.4,-8,-12],[-8,40.4,-24],[-12,-24,20.4]];
  combined.inertiaBodyKgM2.forEach((r,i)=>vec(r,expected[i]));
  const shifted=combineMassProperties(parts.map(p=>({...p,cgBodyM:p.cgBodyM.map((v,i)=>v+[4,-5,6][i])})));
  vec(shifted.cgBodyM,[4,-5,6]);shifted.inertiaBodyKgM2.forEach((r,i)=>vec(r,expected[i]));
  assert.equal(JSON.stringify(parts),snapshot);assert.throws(()=>combineMassProperties([]));
});
test('1B: off-centre force gives r cross F; wind changes relative velocity, not ground velocity',()=>{
  assert.deepEqual(loadAtPoint([3,0,0],[0,2,0]),{forceBodyN:[3,0,0],momentBodyNm:[0,0,-6]});
  const s=state({velocityWorldMs:[10,2,0],orientationBodyToWorld:quaternionFromEuler(0,0,Math.PI/2)});
  vec(airRelativeVelocityBody(s,[-3,0,0]),[2,-13,0]);vec(s.velocityWorldMs,[10,2,0]);
});
test('1B: ten-second force-free translation agrees with closed form',()=>{
  const initial=state({positionWorldM:[1,2,-10],velocityWorldMs:[3,-2,.4]});
  const end=propagate(sphere(),initial,10,.01);
  vec(end.positionWorldM,[31,-18,-6],1e-9);vec(end.velocityWorldMs,[3,-2,.4]);
  near(orientationError(end.orientationBodyToWorld,identity),0);
});
test('1B: gravity is explicit, stays world-down and matches ballistic motion',()=>{
  const body=sphere(),q=quaternionFromEuler(.4,-.5,.6),initial=state({positionWorldM:[0,0,-100],velocityWorldMs:[5,-1,-2],orientationBodyToWorld:q});
  const end=propagate(body,initial,10,.01,()=>({...emptyLoads(),forceWorldN:[0,0,body.massKg*9.80665]}));
  vec(end.positionWorldM,[50,-10,-120+.5*9.80665*100],1e-9);vec(end.velocityWorldMs,[5,-1,-2+9.80665*10],1e-9);
  near(orientationError(end.orientationBodyToWorld,q),0);
});
test('1B: a fixed body force rotates into world axes and gives known acceleration',()=>{
  const end=propagate(sphere(),state({orientationBodyToWorld:quaternionFromEuler(0,0,Math.PI/2)}),10,.01,
    ()=>({...emptyLoads(),forceBodyN:[4,0,0]}));
  vec(end.positionWorldM,[0,100,0],1e-9);vec(end.velocityWorldMs,[0,20,0],1e-9);
});
test('1B: constant principal-axis torque gives the analytic rate and attitude',()=>{
  const end=propagate(sphere(),state(),10,.01,()=>({...emptyLoads(),momentBodyNm:[0,0,.06]}));
  vec(end.angularVelocityBodyRadS,[0,0,2]);near(orientationError(end.orientationBodyToWorld,quaternionFromEuler(0,0,10)),0,1e-7);
});
test('1B: spherical free spin agrees with analytic quaternion through vertical pitch',()=>{
  const body=sphere(),initial=state({angularVelocityBodyRadS:[0,1,0]});let maxNorm=0;
  const end=propagate(body,initial,10,.01,emptyLoads,s=>{
    maxNorm=Math.max(maxNorm,Math.abs(norm(s.orientationBodyToWorld)-1));
    assert.ok(s.orientationBodyToWorld.every(Number.isFinite));
  });
  near(orientationError(end.orientationBodyToWorld,quaternionFromEuler(0,10,0)),0,1e-7);assert.ok(maxNorm<=1e-10);
});
test('1B: diagonal torque-free coupling has the analytical Euler angular accelerations',()=>{
  const body=createRigidBody({massKg:2,inertiaBodyKgM2:[[2,0,0],[0,3,0],[0,0,4]]});
  const d=rigidBodyDerivative(body,state({angularVelocityBodyRadS:[.3,-.4,.5]}),emptyLoads());
  vec(d.angularVelocityBodyDotRadS2,[(3-4)*(-.4)*.5/2,(4-2)*.5*.3/3,(2-3)*.3*(-.4)/4]);
});
test('1B: all tensor cross terms influence angular acceleration and obey I alpha + omega cross I omega = moment',()=>{
  const matrix=[[.24,.012,-.018],[.012,.31,.009],[-.018,.009,.4]],body=createRigidBody({massKg:2,inertiaBodyKgM2:matrix});
  const w=[.3,-.4,.5],moment=[.02,-.01,.03],d=rigidBodyDerivative(body,state({angularVelocityBodyRadS:w}),{...emptyLoads(),momentBodyNm:moment});
  const h=matrix.map(r=>r.reduce((s,v,i)=>s+v*w[i],0)),cross=[w[1]*h[2]-w[2]*h[1],w[2]*h[0]-w[0]*h[2],w[0]*h[1]-w[1]*h[0]];
  vec(matrix.map((r,i)=>r.reduce((s,v,j)=>s+v*d.angularVelocityBodyDotRadS2[j],0)+cross[i]),moment);
});
test('1B: asymmetric torque-free energy and world momentum are conserved with refinement',()=>{
  const results=[.04,.02,.01].map(conservation);
  for(const r of results){assert.ok(r.maxRelativeEnergyDrift<1e-5,JSON.stringify(r));assert.ok(r.maxRelativeMomentumDrift<1e-5,JSON.stringify(r));assert.ok(r.maxQuaternionNormError<=1e-10);}
  for(let i=1;i<results.length;i++){
    assert.ok(results[i].maxRelativeEnergyDrift<results[i-1].maxRelativeEnergyDrift);
    assert.ok(results[i].maxRelativeMomentumDrift<results[i-1].maxRelativeMomentumDrift);
  }
});
test('1B: symmetric planar free-body motion cannot spontaneously drift, bank or yaw',()=>{
  const body=createRigidBody({massKg:2,inertiaBodyKgM2:[[.2,0,0],[0,.3,0],[0,0,.4]]});
  propagate(body,state({velocityWorldMs:[10,0,0]}),10,.01,()=>({...emptyLoads(),forceBodyN:[.2,0,-.4],momentBodyNm:[0,.003,0]}),s=>{
    assert.ok(Math.abs(s.positionWorldM[1])<1e-6);const [roll,,yaw]=eulerFromQuaternion(s.orientationBodyToWorld);
    assert.ok(Math.abs(roll)<1e-6&&Math.abs(yaw)<1e-6);
  });
});
test('1B: loads are reevaluated at all RK4 substages using current time and state',()=>{
  const seen=[],body=sphere();
  const end=stepRigidBody(body,state({velocityWorldMs:[2,0,0]}),.1,s=>{
    seen.push(s);return {...emptyLoads(),forceWorldN:[2*s.timeS,0,0]};
  });
  assert.deepEqual(seen.map(s=>s.timeS),[0,.05,.05,.1]);assert.ok(seen[1].positionWorldM[0]>0);
  near(end.velocityWorldMs[0],2+.1**2/2);near(end.positionWorldM[0],.2+.1**3/6);
  assert.ok(Object.isFrozen(seen[1])&&Object.isFrozen(seen[1].positionWorldM));
});
test('1B: reject corrupt inputs and failed load evaluation without mutating a valid state',()=>{
  const body=sphere(),s=state(),before=JSON.stringify(s);
  for(const dt of [0,-.01,.11,NaN,Infinity])assert.throws(()=>stepRigidBody(body,s,dt));
  assert.throws(()=>stepRigidBody(body,{...s,orientationBodyToWorld:[2,0,0,0]},.01));
  assert.throws(()=>stepRigidBody(body,{...s,velocityWorldMs:[NaN,0,0]},.01));
  assert.throws(()=>createState({...s,positionWorldM:Array(3)}));
  assert.throws(()=>stepRigidBody(body,s,.01,()=>({...emptyLoads(),forceBodyN:Array(3)})));
  assert.throws(()=>stepRigidBody(body,s,.01,()=>({...emptyLoads(),forceBodyN:[Infinity,0,0]})));
  assert.throws(()=>stepRigidBody(body,s,.01,()=>({forceBodyN:[0,0,0]})));
  assert.throws(()=>stepRigidBody(body,s,.01,()=>{throw new Error('Unsupported aerodynamic state');}),/Unsupported/);
  assert.throws(()=>stepRigidBody({},s,.01));
  assert.throws(()=>stepRigidBody(body,{...s,timeS:1e20},.01));
  assert.equal(JSON.stringify(s),before);assert.deepEqual(stepRigidBody(body,s,.01),stepRigidBody(body,s,.01));
});
test('1B: reference fixture records the exact pinned generator and upstream method',()=>{
  const hash=createHash('sha256').update(readFileSync(new URL('../simulation/reference_rigid_body.py',import.meta.url))).digest('hex');
  assert.equal(references.provenance.generatorSha256,hash);assert.equal(references.provenance.aerosandbox,'4.2.10');
  for(const c of references.cases)assert.ok(c.referenceRefinementMaxAbsoluteDelta<1e-8);
});
for(const c of references.cases)test(`1B: independent AeroSandbox/DOP853 trajectory agrees — ${c.id}`,()=>{
  const e=referenceErrors(c);assert.ok(e.positionM<1e-6,JSON.stringify(e));assert.ok(e.velocityMs<1e-6,JSON.stringify(e));
  assert.ok(e.angularVelocityRadS<1e-7,JSON.stringify(e));assert.ok(e.orientationVector<1e-7,JSON.stringify(e));
});
test('1B: smooth coupled motion shows fourth-order step refinement against independent reference',()=>{
  const result=convergence(references.cases.find(c=>c.id==='smooth-state-dependent'));
  assert.ok(result.ratios.every(v=>v>8),JSON.stringify(result));
});
