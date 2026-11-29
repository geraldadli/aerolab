import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {createTrainer3D,lookupTrainerCoefficients,trainerAerodynamicLoads,trainerFlightLoads} from '../simulation/runtime/trainer-3d.js';
import {createState,quaternionFromEuler,bodyToWorld,stepRigidBody,rigidBodyDerivative,combineMassProperties} from '../simulation/runtime/rigid-body.js';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url)));
const data=read('../simulation/data/trainer-3d-v1.json'),reference=read('./fixtures/trainer-3d-reference-v1.json');
const holdout=read('./fixtures/trainer-3d-holdout-v1.json');
const trainer=createTrainer3D(data),m=data.model;
const nominal={reynolds:350000,alphaDeg:4,elevatorDeg:-5,betaDeg:0,aileronDeg:0,rudderDeg:0,pHat:0,qHat:0,rHat:0};
const gates={CX_body:.004,CY_body:.008,CZ_body:.035,Cl_body:.004,Cm_body:.008,Cn_body:.004};
const near=(a,b,tol=1e-10)=>assert.ok(Math.abs(a-b)<=tol,`${a} != ${b}; tolerance ${tol}`);
const vec=(a,b,tol=1e-10)=>a.forEach((v,i)=>near(v,b[i],tol));
function fixture(point=nominal,speed=20,orientation=quaternionFromEuler(0,point.alphaDeg*Math.PI/180,0),wind=[0,0,0]){
  const a=point.alphaDeg*Math.PI/180,b=point.betaDeg*Math.PI/180;
  const vb=[speed*Math.cos(a)*Math.cos(b),speed*Math.sin(b),speed*Math.sin(a)*Math.cos(b)];
  return {state:createState({timeS:0,positionWorldM:[0,0,-100],velocityWorldMs:bodyToWorld(orientation,vb).map((v,i)=>v+wind[i]),
      orientationBodyToWorld:orientation,angularVelocityBodyRadS:[point.pHat*2*speed/m.spanM,point.qHat*2*speed/m.chordM,point.rHat*2*speed/m.spanM]}),
    environment:{densityKgM3:1.225,dynamicViscosityPaS:1.225*speed*m.chordM/point.reynolds,windWorldMs:wind},
    controls:{elevatorDeg:point.elevatorDeg,aileronDeg:point.aileronDeg,rudderDeg:point.rudderDeg}};
}
const aero=f=>trainerAerodynamicLoads(trainer,f.state,f.environment,f.controls);
test('1C: versioned model and reference retain pinned source provenance and fixed error gates',()=>{
  assert.equal(data.id,'trainer-3d-v1');assert.equal(data.provenance.aerosandboxVersion,'4.2.10');
  assert.deepEqual(data.verificationGates,gates);assert.deepEqual(reference.gates,gates);
  for(const [path,hash] of Object.entries(data.provenance.sourceSha256)){
    assert.equal(createHash('sha256').update(readFileSync(new URL('../'+path,import.meta.url))).digest('hex'),hash,path);
    assert.equal(reference.sourceSha256[path],hash);
  }
  assert.equal(reference.points.filter(p=>p.id.startsWith('mixed-')).length,240);
  assert.equal(reference.points.filter(p=>p.id.startsWith('envelope-corner-')).length,512);
});
test('1C: full component inertias reproduce AeroSandbox mass/CG/tensor and retain legacy mass/CG',()=>{
  const combined=combineMassProperties(m.massProperties.components),legacy=read('../dist/aircraft-data/trainer-v1.json').model;
  near(combined.massKg,2.2);near(combined.massKg,legacy.emptyMassKg);
  vec(combined.cgBodyM,[-legacy.cgM[0],legacy.cgM[1],-legacy.cgM[2]]);
  vec(combined.cgBodyM,m.massProperties.cgBodyM);
  combined.inertiaBodyKgM2.forEach((row,i)=>vec(row,m.massProperties.inertiaBodyKgM2[i]));
  assert.ok(Math.abs(combined.inertiaBodyKgM2[0][2])>.001);
  assert.notEqual(combined.inertiaBodyKgM2[0][0],combined.inertiaBodyKgM2[1][1]);
  assert.notEqual(combined.inertiaBodyKgM2[1][1],legacy.pitchInertiaKgM2);
  for(const p of m.massProperties.components)assert.equal(p.evidence,'assumed');
});
test('1C: every development mixed point and all envelope corners meet direct AeroSandbox coefficient gates',()=>{
  for(const p of reference.points){
    const actual=lookupTrainerCoefficients(trainer,p.input);
    actual.forEach((v,i)=>near(v,p.coefficients[i],gates[data.fields[i]]));
    const a=p.input.alphaDeg*Math.PI/180,b=p.input.betaDeg*Math.PI/180,axis=[Math.cos(a)*Math.cos(b),Math.sin(b),Math.sin(a)*Math.cos(b)];
    assert.ok(-actual.slice(0,3).reduce((s,v,i)=>s+v*axis[i],0)>0,`negative drag ${p.id}`);
  }
});
test('1C: neutral lateral coefficients vanish and mirrored perturbations preserve physical symmetry',()=>{
  for(const alphaDeg of [-3,0,4,7]){
    const base=lookupTrainerCoefficients(trainer,{...nominal,alphaDeg});
    for(const i of [1,3,5])near(base[i],0,1e-9);
    const point={...nominal,alphaDeg,betaDeg:1.7,aileronDeg:2.1,rudderDeg:-2.7,pHat:.004,qHat:.001,rHat:-.007};
    const mirrored={...point};for(const k of ['betaDeg','aileronDeg','rudderDeg','pHat','rHat'])mirrored[k]*=-1;
    const a=lookupTrainerCoefficients(trainer,point),b=lookupTrainerCoefficients(trainer,mirrored);
    a.forEach((v,i)=>near(v,[1,3,5].includes(i)?-b[i]:b[i],1e-8));
  }
});
test('1C: 500 rechecked and 500 fresh validation points meet the unchanged gates',()=>{
  assert.equal(holdout.points.length,1000);assert.deepEqual(holdout.gates,gates);
  assert.equal(holdout.recheckedPoints,500);assert.equal(holdout.freshPoints,500);
  assert.deepEqual(holdout.seeds,[20261117,20261118]);
  assert.deepEqual(holdout.sourceSha256,data.provenance.sourceSha256);
  assert.equal(createHash('sha256').update(readFileSync(new URL('../simulation/reference_trainer_3d_holdout.py',import.meta.url))).digest('hex'),holdout.generatorSha256);
  for(const p of holdout.points){
    const actual=lookupTrainerCoefficients(trainer,p.input);
    actual.forEach((v,i)=>near(v,p.coefficients[i],gates[data.fields[i]]));
  }
});
test('1C: aileron/rudder/elevator signs and nominal roll/pitch/yaw damping agree with the control contract',()=>{
  const base=lookupTrainerCoefficients(trainer,nominal);
  assert.ok(lookupTrainerCoefficients(trainer,{...nominal,aileronDeg:2})[3]>base[3]);
  assert.ok(lookupTrainerCoefficients(trainer,{...nominal,rudderDeg:2})[5]>base[5]);
  assert.ok(lookupTrainerCoefficients(trainer,{...nominal,elevatorDeg:-4})[4]<base[4]);
  const beta=lookupTrainerCoefficients(trainer,{...nominal,betaDeg:2});assert.ok(beta[1]<0&&beta[5]>0);
  for(const [key,i,h] of [['pHat',3,.001],['qHat',4,.0003],['rHat',5,.001]]){
    assert.ok(lookupTrainerCoefficients(trainer,{...nominal,[key]:h})[i]<lookupTrainerCoefficients(trainer,{...nominal,[key]:-h})[i],key);
  }
});
test('1C: dimensions, rates and air-relative angles give correct body loads without a second frame conversion',()=>{
  const p={...nominal,betaDeg:1.5,aileronDeg:1,rudderDeg:-2,pHat:.004,qHat:.001,rHat:-.004};
  const f=fixture(p,20,quaternionFromEuler(.2,.1,.5),[-2,1,.3]),r=aero(f),coeff=lookupTrainerCoefficients(trainer,p);
  for(const k of Object.keys(p))near(r.conditions[k],p[k],1e-8);
  const qs=.5*1.225*400*m.wingAreaM2;
  vec(r.forceBodyN,coeff.slice(0,3).map(c=>c*qs));
  vec(r.momentBodyNm,coeff.slice(3).map((c,i)=>c*qs*(i===1?m.chordM:m.spanM)));
  const doubled=fixture(p,20);doubled.environment.densityKgM3*=2;doubled.environment.dynamicViscosityPaS*=2;
  vec(aero(doubled).forceBodyN,r.forceBodyN.map(v=>2*v),1e-8);
  const fast=aero(fixture(p,30));vec(fast.forceBodyN,r.forceBodyN.map(v=>2.25*v),1e-8);
});
test('1C: external forces and gravity are added once at the CG',()=>{
  const f=fixture(),a=aero(f),external={forceBodyN:[1,2,3],forceWorldN:[4,5,6],momentBodyNm:[.1,.2,.3]};
  const loads=trainerFlightLoads(trainer,f.state,f.environment,f.controls,[0,0,9.80665],external);
  vec(loads.forceBodyN,a.forceBodyN.map((v,i)=>v+external.forceBodyN[i]));
  vec(loads.momentBodyNm,a.momentBodyNm.map((v,i)=>v+external.momentBodyNm[i]));
  vec(loads.forceWorldN,[4,5,6+2.2*9.80665]);
});
test('1C: invalid, low-speed, reverse-flow, boundary and excessive-rate inputs fail without clamping',()=>{
  for(const key of Object.keys(nominal)){
    assert.throws(()=>lookupTrainerCoefficients(trainer,{...nominal,[key]:NaN}));
    const [lo,hi]=data.limits[key],delta=(hi-lo)*1e-5;
    assert.throws(()=>lookupTrainerCoefficients(trainer,{...nominal,[key]:hi+delta}));
    assert.throws(()=>lookupTrainerCoefficients(trainer,{...nominal,[key]:lo-delta}));
  }
  assert.throws(()=>aero(fixture(nominal,7)));assert.throws(()=>aero(fixture(nominal,31)));
  const reverse=fixture();reverse.state=createState({...reverse.state,velocityWorldMs:[-20,0,0]});assert.throws(()=>aero(reverse),/Reverse/);
  const bad=fixture();bad.environment.densityKgM3=-1;assert.throws(()=>aero(bad));
  const missing=fixture();delete missing.controls.aileronDeg;assert.throws(()=>aero(missing));
  const fast=fixture({...nominal,pHat:.02});assert.throws(()=>aero(fast),/pHat/);
});
test('1C: corrupted data or mass/reference changes cannot masquerade as a supported model',()=>{
  const edits=[d=>d.fields[0]='CL',d=>d.terms[0]=['betaDeg'],d=>d.scales.pHat=1,
    d=>d.coefficients[0][0][0][0][0]=NaN,d=>d.axes.reynolds[1]=d.axes.reynolds[0],
    d=>d.model.massProperties.massKg=3,d=>d.model.momentReferenceBodyM[0]+=.1,
    d=>d.model.massProperties.components[0].dimensionsM[1]=2];
  for(const edit of edits){const corrupted=structuredClone(data);edit(corrupted);assert.throws(()=>createTrainer3D(corrupted));}
  assert.ok(Object.isFrozen(trainer.data.coefficients[0][0][0]));
});
test('1C: no unsupported aerodynamic stage can silently advance the rigid-body state',()=>{
  const f=fixture({...nominal,aileronDeg:10}),before=JSON.stringify(f.state);
  assert.throws(()=>stepRigidBody(trainer.body,f.state,.005,s=>trainerFlightLoads(trainer,s,f.environment,f.controls,[0,0,9.80665])),/aileron/);
  assert.equal(JSON.stringify(f.state),before);
});
test('1C: applied controls give actual angular acceleration through the full-inertia engine',()=>{
  const neutral=fixture();
  const derivative=f=>rigidBodyDerivative(trainer.body,f.state,trainerFlightLoads(trainer,f.state,f.environment,f.controls,[0,0,9.80665]));
  const base=derivative(neutral).angularVelocityBodyDotRadS2;
  const a=derivative(fixture({...nominal,aileronDeg:1})).angularVelocityBodyDotRadS2;
  const r=derivative(fixture({...nominal,rudderDeg:1})).angularVelocityBodyDotRadS2;
  assert.ok(a[0]>base[0]);assert.ok(r[2]>base[2]);
});
// Short open-loop perturbations: no autopilot/ground contact claims.
function runPerturbation(sign=1,dt=.001){
  // Synthetic free-flight trim fixture: balance forces AND moment before perturbing.
  // This numerical fixture is not a new production trim solver or propulsion map.
  const at=alpha=>{
    let lo=-12,hi=5;
    const point={...nominal,alphaDeg:alpha,reynolds:1.225*15*m.chordM/1.789e-5};
    for(let i=0;i<40;i++){const mid=(lo+hi)/2;if(lookupTrainerCoefficients(trainer,{...point,elevatorDeg:mid})[4]>0)lo=mid;else hi=mid;}
    const f=fixture({...point,elevatorDeg:(lo+hi)/2},15),a=aero(f),world=bodyToWorld(f.state.orientationBodyToWorld,a.forceBodyN);
    const thrust=-world[0]/Math.cos(alpha*Math.PI/180);
    return {f,thrust,residual:world[2]-thrust*Math.sin(alpha*Math.PI/180)+2.2*9.80665};
  };
  let lo=-3,hi=7;
  assert.ok(at(lo).residual>0&&at(hi).residual<0);
  for(let i=0;i<35;i++){const mid=(lo+hi)/2;if(at(mid).residual>0)lo=mid;else hi=mid;}
  const {f,thrust,residual}=at((lo+hi)/2);near(residual,0,1e-7);
  const before=aero(f);near(before.momentBodyNm[1],0,1e-7);
  f.controls.aileronDeg=.2*sign;f.controls.rudderDeg=.2*sign;let s=f.state;
  const external={forceBodyN:[thrust,0,0],forceWorldN:[0,0,0],momentBodyNm:[0,0,0]};
  for(let i=0;i<Math.round(.05/dt);i++)s=stepRigidBody(trainer.body,s,dt,v=>trainerFlightLoads(trainer,v,f.environment,f.controls,[0,0,9.80665],external));
  return s;
}
test('1C: short free-flight control responses mirror and converge before ground handling',()=>{
  const a=runPerturbation(1),b=runPerturbation(-1),fine=runPerturbation(1,.0005);
  near(a.positionWorldM[0],b.positionWorldM[0],1e-8);near(a.positionWorldM[1],-b.positionWorldM[1],1e-8);
  near(a.angularVelocityBodyRadS[0],-b.angularVelocityBodyRadS[0],1e-8);
  near(a.angularVelocityBodyRadS[2],-b.angularVelocityBodyRadS[2],1e-8);
  assert.ok(a.angularVelocityBodyRadS[0]>0&&a.angularVelocityBodyRadS[2]>0);
  vec(a.positionWorldM,fine.positionWorldM,1e-7);vec(a.angularVelocityBodyRadS,fine.angularVelocityBodyRadS,1e-7);
});
