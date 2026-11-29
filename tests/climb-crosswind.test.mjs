import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {steadyClimbEnvironment} from '../simulation/runtime/climb-crosswind.js';
import {assessCrosswindClimb} from '../simulation/runtime/crosswind-assessment.js';
import {CALM_ENVIRONMENT,createCalmTakeoff,takeoffCommand} from '../simulation/runtime/calm-takeoff.js';
import {createCalmClimb,runCalmClimb,climbGuidance} from '../simulation/runtime/calm-climb.js';
import {airRelativeVelocityBody} from '../simulation/runtime/rigid-body.js';
import {calibrated} from './helpers/calibration-cases.mjs';
const saved=JSON.parse(readFileSync(new URL('../docs/flight-climb-verification.json',import.meta.url))).runs[0];
const f=JSON.parse(readFileSync(new URL('./fixtures/lateral-allocation-cases.json',import.meta.url))).cases[0];
test('crosswind: explicit world-axis signs, immutable environment and exact zero-wind identity',()=>{
  assert.equal(steadyClimbEnvironment(CALM_ENVIRONMENT,0),CALM_ENVIRONMENT);
  for(const w of [-.5,-.25,-.1,.1,.25,.5]){
    const env=steadyClimbEnvironment(CALM_ENVIRONMENT,w);assert.deepEqual(env.windWorldMs,[0,w,0]);
    assert.ok(Object.isFrozen(env.windWorldMs));assert.equal(env.densityKgM3,CALM_ENVIRONMENT.densityKgM3);
  }
  assert.deepEqual(CALM_ENVIRONMENT.windWorldMs,[0,0,0]);
});
test('crosswind: reject unbounded input and a non-calm base; require full observation',()=>{
  for(const value of [.51,-.51,NaN,Infinity,'0.1',null])assert.throws(()=>steadyClimbEnvironment(CALM_ENVIRONMENT,value));
  assert.throws(()=>steadyClimbEnvironment({...CALM_ENVIRONMENT,windWorldMs:[1,0,0]},.1));
  assert.throws(()=>runCalmClimb(createCalmClimb(calibrated),{climbCrosswindMs:.1}),/15 s/);
});
test('crosswind: airspeed subtracts wind; ground-referenced path state is not rewritten',()=>{
  const s={...f.state,orientationBodyToWorld:[1,0,0,0],velocityWorldMs:[15,.1,-1]},before=JSON.stringify(s);
  const env=steadyClimbEnvironment(CALM_ENVIRONMENT,.25);
  assert.deepEqual(airRelativeVelocityBody(s,env.windWorldMs),[15,-.15,-1]);
  const m=createCalmClimb(calibrated),a=climbGuidance(m,s,{path:0,speed:0},env),b=climbGuidance(m,s);
  assert.notEqual(a.throttle,b.throttle);assert.equal(JSON.stringify(s),before);
});
test('crosswind: control and propulsion use air-relative state consistently; no ground override',()=>{
  const m=createCalmTakeoff(calibrated),env=steadyClimbEnvironment(CALM_ENVIRONMENT,.25);
  const shifted={...f.state,velocityWorldMs:f.state.velocityWorldMs.map((v,i)=>v+env.windWorldMs[i])};
  const guidance={pitchTargetDeg:4,throttle:.3};
  const a=takeoffCommand(m,f.state,f.actuators,'airborne',guidance);
  const b=takeoffCommand(m,shifted,f.actuators,'airborne',guidance,env);
  for(const k of Object.keys(a.requested))assert.ok(Math.abs(a.requested[k]-b.requested[k])<1e-9);
  a.targetAeroMomentBodyNm.forEach((v,i)=>assert.ok(Math.abs(v-b.targetAeroMomentBodyNm[i])<1e-12));
  assert.throws(()=>takeoffCommand(m,f.state,f.actuators,'rotate',null,env),/airborne-only/);
});
const fixture=fn=>{
  const last=saved.trace.at(-1),trace=Array.from({length:1179},(_,i)=>{
    const timeS=3.22+i*.01,[y,vy]=fn(timeS);
    return {...last,timeS,state:{...last.state,timeS,positionWorldM:[80+(timeS-3.22)*15,y,-20],velocityWorldMs:[15,vy,-1]},actuatorStatus:{saturated:{}}};
  });
  return {...saved,ok:true,fullyCalibrated:true,trace,state:trace.at(-1).state,crosswindExperiment:{entryTimeS:3.22,crosswindMs:.1}};
};
test('crosswind acceptance: persistent offset fails even when flight and site pass',()=>{
  const good=assessCrosswindClimb(fixture(t=>t<7?[.2,.08]:[.05,.01]));assert.ok(good.accepted,JSON.stringify(good.reasons));
  const bad=assessCrosswindClimb(fixture(()=>[.2,0]));assert.equal(bad.completed,true);assert.equal(bad.site.ok,true);assert.equal(bad.pathAccepted,false);assert.equal(bad.accepted,false);
});
test('crosswind acceptance: truncation, late entry, regrowth and nonfinite data reject',()=>{
  for(const fn of [t=>[t<10?.2:0,0],t=>[t<12?0:.2,0],()=>[NaN,0],()=>[0,.1]])assert.equal(assessCrosswindClimb(fixture(fn)).accepted,false);
  for(const mutate of [r=>r.trace.pop(),r=>r.trace.splice(40,1),r=>r.ok=false,r=>r.fullyCalibrated=false]){
    const r=fixture(()=>[0,0]);mutate(r);assert.equal(assessCrosswindClimb(r).accepted,false);
  }
});
test('crosswind acceptance: control-rate violation and saturation cannot pass',()=>{
  const a=fixture(()=>[0,0]);a.trace[40].actuators={...a.trace[40].actuators,aileronDeg:4};assert.equal(assessCrosswindClimb(a).accepted,false);
  const b=fixture(()=>[0,0]);b.trace[40].actuatorStatus={saturated:{rudderDeg:true}};assert.equal(assessCrosswindClimb(b).accepted,false);
});
