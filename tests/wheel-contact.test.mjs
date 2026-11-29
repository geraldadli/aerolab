import test from 'node:test';
import assert from 'node:assert/strict';
import {createWheelContacts,createTrainerWheelContacts,wheelContactLoads,stepWithWheelContacts} from '../simulation/runtime/wheel-contact.js';
import {bodyToWorld,quaternionFromEuler,rigidBodyDerivative,invariants} from '../simulation/runtime/rigid-body.js';
import {state,trainer} from './helpers/ground-cases.mjs';
import {dot,cross} from '../simulation/runtime/ground-math.js';
const gear=createTrainerWheelContacts(),g=9.80665,weight=trainer.body.massKg*g;
const near=(a,b,t=1e-10)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}; tolerance ${t}`);
const vec=(a,b,t=1e-10)=>a.forEach((x,i)=>near(x,b[i],t));
const gravity=()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,weight],momentBodyNm:[0,0,0]});
const settled=()=>state({positionWorldM:[0,0,-.18+weight/6000]});
function run(initial,duration,h=.0005){let s=initial,events=[];for(let i=0;i<Math.round(duration/.01);i++){const r=stepWithWheelContacts(trainer.body,gear,s,.01,gravity,{maxSubstepS:h});s=r.state;events.push(...r.events);}return {state:s,events};}
test('1D wheels: analytic static three-wheel support balances weight and pitch/roll',()=>{
  const s=settled(),a=wheelContactLoads(gear,s);near(a.forceWorldN[2],-weight);vec(a.momentBodyNm,[0,0,0]);
  vec(a.contacts.map(c=>c.normalN),[weight*5/12,weight*5/12,weight/6]);
  const d=rigidBodyDerivative(trainer.body,s,{...a,forceWorldN:[0,0,a.forceWorldN[2]+weight]});
  vec(d.velocityWorldDotMs2,[0,0,0]);vec(d.angularVelocityBodyDotRadS2,[0,0,0]);
});
test('1D wheels: a single compression/damper fixture matches analytic force and moment',()=>{
  const single=createWheelContacts({wheels:[{id:'test',offsetBodyM:[.2,.3,.18],springNPerM:1000,damperNsPerM:10,maxCompressionM:.04,slipRegularizationMs:.05,rollingCoefficient:0,lateralCoefficient:0,headingRad:0}]});
  const s=state({positionWorldM:[0,0,-.17],velocityWorldMs:[0,0,.2]}),a=wheelContactLoads(single,s);
  vec(a.forceWorldN,[0,0,-12]);vec(a.momentBodyNm,[-3.6,2.4,0]);near(a.springEnergyJ,.05);near(a.dissipationW,-.4);
});
test('1D wheels: no airborne reaction and no attractive normal force on rapid unloading',()=>{
  const airborne=wheelContactLoads(gear,state({positionWorldM:[0,0,-1]}));vec(airborne.forceWorldN,[0,0,0]);
  const unload=wheelContactLoads(gear,state({positionWorldM:settled().positionWorldM,velocityWorldMs:[0,0,-10]}));
  assert.ok(unload.contacts.every(c=>c.normalN===0));assert.ok(unload.dissipationW<0);
});
test('1D wheels: forward/reverse/lateral friction opposes slip and respects the ellipse',()=>{
  for(const v of [[2,0,0],[-2,0,0],[0,2,0],[2,2,0],[1e-8,-1e-8,0]]){
    const a=wheelContactLoads(gear,state({...settled(),velocityWorldMs:v}));
    for(const [i,c] of a.contacts.entries()){
      assert.ok(c.frictionPowerW<=0&&c.dissipationW<=1e-10);
      const w=gear.wheels[i];assert.ok((c.forceWorldN[0]/(w.rollingCoefficient*c.normalN))**2+(c.forceWorldN[1]/(w.lateralCoefficient*c.normalN))**2<=1+1e-12);
    }
    assert.ok(dot(a.forceWorldN,v)<=0);
  }
});
test('1D wheels: contact point velocities include rotation, and moments use r cross F',()=>{
  const s=state({...settled(),angularVelocityBodyRadS:[.01,.02,.1]}),a=wheelContactLoads(gear,s);
  let moment=[0,0,0];
  a.contacts.forEach((c,i)=>{const r=gear.wheels[i].offsetBodyM;vec(c.pointVelocityWorldMs,cross(s.angularVelocityBodyRadS,r));const torque=cross(r,c.forceWorldN);moment=moment.map((x,j)=>x+torque[j]);});
  vec(a.momentBodyNm,moment);assert.ok(a.dissipationW<=0);
});
test('1D wheels: runway datum and yaw rotation preserve contact physics',()=>{
  const a=wheelContactLoads(gear,state({...settled(),velocityWorldMs:[1,.1,0]}));
  const q=quaternionFromEuler(0,0,.7),b=wheelContactLoads(gear,state({...settled(),positionWorldM:[0,0,settled().positionWorldM[2]+15],orientationBodyToWorld:q,velocityWorldMs:bodyToWorld(q,[1,.1,0])}),15);
  vec(bodyToWorld(q,a.forceWorldN),b.forceWorldN,1e-9);vec(a.momentBodyNm,b.momentBodyNm,1e-9);
});
test('1D wheels: structural strikes, over-compression, corrupt models and oversized steps reject',()=>{
  assert.throws(()=>createWheelContacts({wheels:[]}));
  assert.throws(()=>createWheelContacts({wheels:[{...gear.wheels[0],springNPerM:-1}]}));
  assert.throws(()=>createWheelContacts({wheels:[gear.wheels[0],gear.wheels[0]]}));
  const unguarded=createWheelContacts({wheels:gear.wheels});
  assert.throws(()=>wheelContactLoads(unguarded,state({positionWorldM:[0,0,-.1]})),/over-compression/);
  assert.throws(()=>wheelContactLoads(gear,state({positionWorldM:[0,0,-.18],orientationBodyToWorld:quaternionFromEuler(.5,0,0)})),/strike/);
  assert.throws(()=>stepWithWheelContacts(trainer.body,gear,settled(),.1,gravity));
  assert.throws(()=>stepWithWheelContacts(trainer.body,gear,settled(),.01,gravity,{maxSubstepS:.01}));
});
test('1D wheels: unsupported substages fail without mutating the initial state',()=>{
  const initial=state({velocityWorldMs:[0,0,20]}),before=JSON.stringify(initial);
  assert.throws(()=>stepWithWheelContacts(trainer.body,gear,initial,.02,gravity),/strike|compression/);
  assert.equal(JSON.stringify(initial),before);
});
test('1D wheels: dropped trainer settles to static load balance without energy creation',()=>{
  let s=state({positionWorldM:[0,0,-.19]}),energy0=-weight*s.positionWorldM[2],maxEnergy=energy0;
  for(let i=0;i<200;i++){
    const r=stepWithWheelContacts(trainer.body,gear,s,.01,gravity);s=r.state;
    const inv=invariants(trainer.body,s),energy=inv.translationalEnergyJ+inv.rotationalEnergyJ-weight*s.positionWorldM[2]+r.contact.springEnergyJ;
    maxEnergy=Math.max(maxEnergy,energy);
  }
  assert.ok(maxEnergy<=energy0*1.002);assert.ok(Math.abs(s.velocityWorldMs[2])<1e-4);
  near(wheelContactLoads(gear,s).forceWorldN[2],-weight,.02);near(s.positionWorldM[2],settled().positionWorldM[2],1e-5);
});
test('1D wheels: fixed-wheel lateral slides mirror and slow down',()=>{
  const a=run(state({...settled(),velocityWorldMs:[0,.25,0]}),.3).state;
  const b=run(state({...settled(),velocityWorldMs:[0,-.25,0]}),.3).state;
  near(a.positionWorldM[1],-b.positionWorldM[1],1e-9);near(a.angularVelocityBodyRadS[0],-b.angularVelocityBodyRadS[0],1e-9);
  assert.ok(Math.abs(a.velocityWorldMs[1])<.25);
});
test('1D wheels: three substep refinements converge for a drop and bracket first contact',()=>{
  const runs=[.0005,.00025,.000125].map(h=>run(state({positionWorldM:[0,0,-.19],velocityWorldMs:[.3,0,0]}),.25,h));
  vec(runs[1].state.positionWorldM,runs[2].state.positionWorldM,1e-4);vec(runs[1].state.velocityWorldMs,runs[2].state.velocityWorldMs,1e-3);
  const expected=Math.sqrt(2*.01/g);
  for(const r of runs){const first=r.events.find(e=>e.type==='contact');assert.ok(first);assert.ok(Math.abs(first.timeBracketS[0]-expected)<.001);assert.ok(first.timeBracketS[1]-first.timeBracketS[0]<=.0005+1e-12);}
  // Contact onset has a damping-force jump. Error is not monotonically ordered
  // by the event's phase within each step; require both refinements to meet the
  // predeclared absolute gates, not a fictitious smooth-ODE convergence order.
  vec(runs[0].state.positionWorldM,runs[2].state.positionWorldM,1e-4);
  vec(runs[0].state.velocityWorldMs,runs[2].state.velocityWorldMs,1e-3);
});
test('1D wheels: first vertical compression agrees with a closed-form damped oscillator',()=>{
  const contactTime=Math.sqrt(.02/g),end=contactTime+.01,impact=g*contactTime;
  const mass=2.2,k=6000,c=84,a=c/(2*mass),wd=Math.sqrt(k/mass-a*a),eq=weight/k,t=.01;
  const B=(impact-a*eq)/wd,decay=Math.exp(-a*t);
  const compression=eq+decay*(-eq*Math.cos(wd*t)+B*Math.sin(wd*t));
  const speed=decay*(a*eq*Math.cos(wd*t)-a*B*Math.sin(wd*t)+eq*wd*Math.sin(wd*t)+B*wd*Math.cos(wd*t));
  let s=state({positionWorldM:[0,0,-.19]});
  while(s.timeS<end-1e-12)s=stepWithWheelContacts(trainer.body,gear,s,Math.min(.01,end-s.timeS),gravity,{maxSubstepS:.000125}).state;
  near(s.positionWorldM[2],-.18+compression,1e-4);near(s.velocityWorldMs[2],speed,1e-3);
});
test('1D wheels: upward force unloads and separates wheels instead of clamping height',()=>{
  let s=settled(),events=[];
  for(let i=0;i<20;i++){const r=stepWithWheelContacts(trainer.body,gear,s,.01,()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,-weight],momentBodyNm:[0,0,0]}));s=r.state;events.push(...r.events);}
  assert.ok(s.positionWorldM[2]<-.18);assert.ok(events.some(e=>e.type==='separation'));
  assert.ok(wheelContactLoads(gear,s).contacts.every(c=>c.normalN===0));
});
