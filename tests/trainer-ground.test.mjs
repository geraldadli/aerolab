import test from 'node:test';
import assert from 'node:assert/strict';
import {trainer,state,environment,controls} from './helpers/ground-cases.mjs';
import {createTrainerGround,trainerGroundLoads,stepTrainerGround} from '../simulation/runtime/trainer-ground.js';
import {lowSpeedAirLoads} from '../simulation/runtime/low-speed-air.js';
import {wheelContactLoads} from '../simulation/runtime/wheel-contact.js';
import {invariants} from '../simulation/runtime/rigid-body.js';
const model=createTrainerGround(trainer),weight=2.2*9.80665;
const near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}; tolerance ${t}`);
const vec=(a,b,t=1e-9)=>a.forEach((x,i)=>near(x,b[i],t));
const settled=()=>state({positionWorldM:[0,0,-.18+weight/6000]});
function run(initial,env,duration,h=.0005){let s=initial,result;for(let i=0;i<Math.round(duration/.01);i++){result=stepTrainerGround(model,s,.01,env,controls,{maxSubstepS:h});s=result.state;}return result;}
test('1D combined: gravity, aerodynamic loads and wheel moments are added exactly once',()=>{
  const s=state({...settled(),velocityWorldMs:[3,.1,0]}),a=lowSpeedAirLoads(model.air,s,environment,controls),w=wheelContactLoads(model.gear,s),all=trainerGroundLoads(model,s,environment,controls);
  vec(all.forceBodyN,a.forceBodyN);vec(all.forceWorldN,w.forceWorldN.map((x,i)=>x+(i===2?weight:0)));
  vec(all.momentBodyNm,a.momentBodyNm.map((x,i)=>x+w.momentBodyNm[i]));
});
test('1D combined: still-air parked trainer remains balanced without an autopilot',()=>{
  const initial=settled(),r=run(initial,environment,.5);
  vec(r.state.positionWorldM,initial.positionWorldM);vec(r.state.velocityWorldMs,[0,0,0]);vec(r.state.angularVelocityBodyRadS,[0,0,0]);
  assert.equal(r.aerodynamicRegime,'assumed-low-speed');assert.equal(r.status,'development-only');
});
test('1D combined: unpowered rolling trainer slows down and does not gain mechanical energy',()=>{
  let s=state({...settled(),velocityWorldMs:[3,0,0]});
  const energy=s=>{const i=invariants(model.body,s);return i.translationalEnergyJ+i.rotationalEnergyJ-weight*s.positionWorldM[2]+wheelContactLoads(model.gear,s).springEnergyJ;};
  const start=energy(s);let max=start;
  for(let i=0;i<70;i++){s=stepTrainerGround(model,s,.01,environment,controls).state;max=Math.max(max,energy(s));}
  assert.ok(max<=start*1.002);assert.ok(s.velocityWorldMs[0]<3&&s.velocityWorldMs[0]>0);
  near(s.positionWorldM[1],0);near(s.angularVelocityBodyRadS[0],0);near(s.angularVelocityBodyRadS[2],0);
});
test('1D combined: signed crosswinds mirror displacement, bank and yaw during ground response',()=>{
  const a=run(settled(),{...environment,windWorldMs:[0,3,0]},.4).state,b=run(settled(),{...environment,windWorldMs:[0,-3,0]},.4).state;
  vec(a.positionWorldM,[b.positionWorldM[0],-b.positionWorldM[1],b.positionWorldM[2]],1e-8);
  vec(a.angularVelocityBodyRadS,[-b.angularVelocityBodyRadS[0],b.angularVelocityBodyRadS[1],-b.angularVelocityBodyRadS[2]],1e-8);
  assert.ok(a.positionWorldM[1]>0);assert.ok(Math.abs(a.angularVelocityBodyRadS[2])>1e-7);
});
test('1D combined: rolling with crosswind passes three-substep convergence gates',()=>{
  const initial=state({...settled(),velocityWorldMs:[3,.1,0]}),env={...environment,windWorldMs:[-1,.5,0]};
  const runs=[.0005,.00025,.000125].map(h=>run(initial,env,.25,h).state);
  for(const r of runs.slice(0,2)){
    vec(r.positionWorldM,runs[2].positionWorldM,1e-4);vec(r.velocityWorldMs,runs[2].velocityWorldMs,1e-3);
    vec(r.angularVelocityBodyRadS,runs[2].angularVelocityBodyRadS,1e-3);
  }
});
test('1D combined: unsupported high-speed sideslip returns no new state or success',()=>{
  const initial=settled(),before=JSON.stringify(initial);
  assert.throws(()=>stepTrainerGround(model,initial,.01,{...environment,windWorldMs:[0,9,0]},controls));
  assert.equal(JSON.stringify(initial),before);
});
test('1D combined: calm, headwind, tailwind and crosswind remain finite at two air densities',()=>{
  for(const densityKgM3 of [.9,1.225])for(const windWorldMs of [[0,0,0],[-3,0,0],[3,0,0],[0,3,0]]){
    const result=run(settled(),{...environment,densityKgM3,windWorldMs},.2);
    assert.ok([...result.state.positionWorldM,...result.state.velocityWorldMs,...result.state.angularVelocityBodyRadS].every(Number.isFinite));
    assert.ok(result.contact.contacts.every(c=>c.normalN>=0&&c.compressionM<.035));
    assert.equal(result.aerodynamicRegime,'assumed-low-speed');
  }
});
