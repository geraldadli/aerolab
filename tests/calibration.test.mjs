import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {trainer,air,environment,controls,state} from './helpers/ground-cases.mjs';
import {data,calibrated,accelerationProbe} from './helpers/calibration-cases.mjs';
import {createCalibratedAir,lookupLowReCoefficients,calibratedAirLoads} from '../simulation/runtime/calibrated-air.js';
import {createCalibratedGear,parkedTrainerState} from '../simulation/runtime/calibrated-gear.js';
import {initializeCalibratedGround,stepCalibratedGround} from '../simulation/runtime/calibrated-ground.js';
import {wheelContactLoads,stepWithWheelContacts} from '../simulation/runtime/wheel-contact.js';
import {lowSpeedAirLoads} from '../simulation/runtime/low-speed-air.js';
import {trainerAerodynamicLoads,lookupTrainerCoefficients} from '../simulation/runtime/trainer-3d.js';
import {invariants} from '../simulation/runtime/rigid-body.js';
const read=p=>JSON.parse(readFileSync(new URL(p,import.meta.url)));
const reference=read('fixtures/trainer-low-re-reference-v1.json'),holdout=read('fixtures/trainer-low-re-holdout-v1.json');
const near=(a,b,t=1e-10)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}; tolerance ${t}`);
const vec=(a,b,t=1e-10)=>a.forEach((v,i)=>near(v,b[i],t));
const gates={CX_body:.004,CY_body:.008,CZ_body:.035,Cl_body:.004,Cm_body:.008,Cn_body:.004};
const loads=(s,e=environment,c=controls)=>calibratedAirLoads(calibrated.air,s,e,c);
test('calibration: source provenance, frozen gates and fresh reference batches are reproducible',()=>{
  assert.equal(data.provenance.aerosandboxVersion,'4.2.10');assert.deepEqual(data.verificationGates,gates);
  for(const [path,hash] of Object.entries(data.provenance.sourceSha256)){
    assert.equal(createHash('sha256').update(readFileSync(new URL('../'+path,import.meta.url))).digest('hex'),hash,path);
    assert.equal(reference.sourceSha256[path],hash);assert.equal(holdout.sourceSha256[path],hash);
  }
  assert.equal(reference.points.length,1012);assert.equal(holdout.points.length,500);assert.notEqual(reference.seed,holdout.seed);
  assert.deepEqual(reference.gates,gates);assert.deepEqual(holdout.gates,gates);
});
test('calibration: all 1512 direct low-Re points meet unchanged six-component error gates',()=>{
  for(const p of [...reference.points,...holdout.points])lookupLowReCoefficients(calibrated.air,p.input).forEach((v,i)=>near(v,p.coefficients[i],gates[data.fields[i]]));
});
test('calibration: old 14-case force/moment discrepancies fall below 0.10 N and 0.02 N m',()=>{
  let oldForce=0,newForce=0,oldMoment=0,newMoment=0;
  for(const p of read('fixtures/low-speed-model-comparison-v1.json').points){
    const a=p.alphaDeg*Math.PI/180,s=state({velocityWorldMs:[p.speedMs*Math.cos(a),0,p.speedMs*Math.sin(a)]});
    const old=lowSpeedAirLoads(air,s,environment,controls),current=loads(s);
    oldForce=Math.max(oldForce,...old.forceBodyN.map((x,i)=>Math.abs(x-p.forceBodyN[i])));newForce=Math.max(newForce,...current.forceBodyN.map((x,i)=>Math.abs(x-p.forceBodyN[i])));
    oldMoment=Math.max(oldMoment,...old.momentBodyNm.map((x,i)=>Math.abs(x-p.momentBodyNm[i])));newMoment=Math.max(newMoment,...current.momentBodyNm.map((x,i)=>Math.abs(x-p.momentBodyNm[i])));
  }
  assert.ok(newForce<.10&&newMoment<.02);assert.ok(newForce<oldForce/10&&newMoment<oldMoment/10);
});
test('calibration: Reynolds join, low-flow blend, 8/10 m/s and angular taper are continuous',()=>{
  const m=trainer.data.model,vForRe=re=>re*environment.dynamicViscosityPaS/(environment.densityKgM3*m.chordM);
  for(const v of [vForRe(20000),vForRe(21000),vForRe(100000),8,10]){
    const a=loads(state({velocityWorldMs:[v-1e-7,0,0]})),b=loads(state({velocityWorldMs:[v+1e-7,0,0]}));
    vec(a.forceBodyN,b.forceBodyN,1e-4);vec(a.momentBodyNm,b.momentBodyNm,1e-4);
  }
  for(const speed of [4,7,8,9])for(const alpha of [6.8,8]){
    if(speed>8&&alpha===8)continue; // Outside the high-speed table must throw, not extrapolate.
    const f=angle=>loads(state({velocityWorldMs:[speed*Math.cos(angle*Math.PI/180),0,speed*Math.sin(angle*Math.PI/180)]}));
    vec(f(alpha-1e-7).forceBodyN,f(alpha+1e-7).forceBodyN,1e-4);
  }
  const p={reynolds:100000,alphaDeg:2,elevatorDeg:-4,betaDeg:1,aileronDeg:1,rudderDeg:-1,pHat:.002,qHat:.001,rHat:-.002};
  vec(lookupLowReCoefficients(calibrated.air,p),lookupTrainerCoefficients(trainer,p),1e-10);
});
test('calibration: zero/reverse/crossflow fallback stays explicit and never claims measured evidence',()=>{
  for(const v of [[0,0,0],[-3,0,0],[0,3,0]]){
    const a=loads(state({velocityWorldMs:v}));assert.equal(a.calibrationWeight,0);assert.equal(a.regime,'assumed-outside-calibration');assert.equal(a.measuredValidation,false);
  }
  const speed=20500*environment.dynamicViscosityPaS/(environment.densityKgM3*trainer.data.model.chordM);
  near(loads(state({velocityWorldMs:[speed,0,0]})).calibrationWeight,.5,1e-10);
  assert.equal(loads(state({velocityWorldMs:[3,0,0]})).calibrationWeight,1);
});
test('calibration: higher-speed loads remain identical to stage 1C, with strict unsupported-state rejection',()=>{
  for(const speed of [10,15,25]){const s=state({velocityWorldMs:[speed,0,0]}),a=loads(s),b=trainerAerodynamicLoads(trainer,s,environment,controls);vec(a.forceBodyN,b.forceBodyN,0);vec(a.momentBodyNm,b.momentBodyNm,0);}
  assert.throws(()=>loads(state({velocityWorldMs:[0,9,0]})));
  assert.throws(()=>loads(state({velocityWorldMs:[9,0,0],angularVelocityBodyRadS:[0,2,0]})));
  assert.throws(()=>loads(state(),environment,{...controls,rudderDeg:5}));
});
test('calibration: corrupt low-Re data and queries reject rather than clamping',()=>{
  for(const edit of [d=>d.fields[0]='CL',d=>d.axes.reynolds[0]=0,d=>d.coefficients[0][0][0][0][0]=NaN]){const bad=structuredClone(data);edit(bad);assert.throws(()=>createCalibratedAir(trainer,bad));}
  assert.throws(()=>lookupLowReCoefficients(calibrated.air,{...reference.points[0].input,reynolds:19999}));
  assert.throws(()=>lookupLowReCoefficients(calibrated.air,{...reference.points[0].input,betaDeg:NaN}));
});
test('gear targets: load shares, target sag and heave damping ratio determine coefficients analytically',()=>{
  const p=calibrated.gearProfile,w=wheelContactLoads(p.gear,parkedTrainerState(p)),weight=2.2*9.80665;
  vec(w.contacts.map(c=>c.normalN),[weight*5/12,weight*5/12,weight/6]);vec(w.momentBodyNm,[0,0,0]);
  w.contacts.forEach(c=>near(c.compressionM,.004));
  const K=p.gear.wheels.reduce((s,w)=>s+w.springNPerM,0),C=p.gear.wheels.reduce((s,w)=>s+w.damperNsPerM,0);
  near(K,weight/.004);near(C/(2*Math.sqrt(K*2.2)),.65);
  near(parkedTrainerState(p,100).positionWorldM[2],99.824);
  assert.match(p.evidence,/not measured/);
});
test('gear targets: invalid, unsupported or misspelled targets fail explicitly',()=>{
  for(const p of [{staticSagM:0},{staticSagM:.03},{heaveDampingRatio:NaN},{rollingCoefficient:-1},{staticSag:.004}])assert.throws(()=>createCalibratedGear(trainer,p));
});
test('gear targets: low/nominal/high sensitivity cases settle, dissipate energy and support weight',()=>{
  for(const options of [{staticSagM:.003,heaveDampingRatio:.45},{},{staticSagM:.006,heaveDampingRatio:.85}]){
    const profile=createCalibratedGear(trainer,options);let s=state({positionWorldM:[0,0,-.19]}),weight=2.2*9.80665;
    const energy=(s,c)=>{const i=invariants(trainer.body,s);return i.translationalEnergyJ+i.rotationalEnergyJ-weight*s.positionWorldM[2]+c.springEnergyJ;};
    const start=energy(s,wheelContactLoads(profile.gear,s));let max=start;
    for(let i=0;i<200;i++){const r=stepWithWheelContacts(trainer.body,profile.gear,s,.01,()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,weight],momentBodyNm:[0,0,0]}));s=r.state;max=Math.max(max,energy(s,r.contact));}
    assert.ok(max<=start*1.002);assert.ok(Math.abs(s.velocityWorldMs[2])<1e-4);near(wheelContactLoads(profile.gear,s).forceWorldN[2],-weight,.02);
  }
});
test('calibrated bench: rest and mirrored low-speed crosswind remain consistent',()=>{
  const start=initializeCalibratedGround(calibrated),rest=stepCalibratedGround(calibrated,start,.01,environment,controls);vec(rest.state.velocityWorldMs,[0,0,0],1e-10);
  const runs=[1,-1].map(sign=>{let s=start;for(let i=0;i<20;i++)s=stepCalibratedGround(calibrated,s,.01,{...environment,windWorldMs:[0,sign*3,0]},controls).state;return s;});
  vec(runs[0].positionWorldM,[runs[1].positionWorldM[0],-runs[1].positionWorldM[1],runs[1].positionWorldM[2]],1e-8);
});
test('gear targets: three timestep refinements agree during the contact transient',()=>{
  const profile=calibrated.gearProfile,runs=[.0005,.00025,.000125].map(h=>{
    let s=state({positionWorldM:[0,0,-.19]});
    for(let i=0;i<25;i++)s=stepWithWheelContacts(trainer.body,profile.gear,s,.01,()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,2.2*9.80665],momentBodyNm:[0,0,0]}),{maxSubstepS:h}).state;
    return s;
  });
  for(const s of runs.slice(0,2)){vec(s.positionWorldM,runs[2].positionWorldM,1e-4);vec(s.velocityWorldMs,runs[2].velocityWorldMs,1e-3);}
});
test('calibrated bench: synthetic acceleration crosses low-Re and 8 m/s transitions on its wheels',()=>{
  const coarse=accelerationProbe(),fine=accelerationProbe(.00025);
  assert.ok(coarse.state.velocityWorldMs[0]>=8.5&&fine.state.velocityWorldMs[0]>=8.5);
  assert.ok(coarse.minimumWheelLoadN>0&&fine.minimumWheelLoadN>0);
  assert.ok(coarse.fullSteps>0&&coarse.partialSteps>0);
  near(coarse.state.timeS,fine.state.timeS,1e-8);vec(coarse.state.positionWorldM,fine.state.positionWorldM,1e-4);vec(coarse.state.velocityWorldMs,fine.state.velocityWorldMs,1e-3);
});
