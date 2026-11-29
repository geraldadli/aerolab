import test from 'node:test';
import assert from 'node:assert/strict';
import {calibrated} from './helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb,climbGuidance} from '../simulation/runtime/calm-climb.js';
import {runCalmTakeoff,batteryEnergyIncrementWh,takeoffCommand} from '../simulation/runtime/calm-takeoff.js';
import {ACTUATOR_LIMITS} from '../simulation/runtime/flight-actuators.js';
import {state} from './helpers/ground-cases.mjs';
const model=createCalmClimb(calibrated),near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}`);
let coarse;
test('climb stage 1: preserve the exact first-liftoff state, actuator and energy history',()=>{
  const baseline=runCalmTakeoff(model.takeoff),r=runCalmClimb(model,{stopAfter:'climb'});assert.ok(r.ok,r.reason);
  assert.deepEqual(r.baseline.state,baseline.state);assert.equal(r.baseline.energyWh,baseline.energyWh);
  for(let i=0;i<baseline.trace.length;i++){assert.deepEqual(r.trace[i].state,baseline.trace[i].state);assert.deepEqual(r.trace[i].actuators,baseline.trace[i].actuators);}
  assert.ok(r.sustained.timeS-r.sustained.fromTimeS>=3-1e-8);assert.equal(r.clearanceEvent,null);assert.ok(r.clearance.minimumHeightM<15);
});
test('climb stage 2: 15 m uses the lowest envelope point, then holds clearance and climb',()=>{
  coarse=runCalmClimb(model);const r=coarse;assert.ok(r.ok,r.reason);assert.ok(r.fullyCalibrated);
  const event=r.clearanceEvent;assert.ok(event&&event.cgHeightM>15);assert.ok(event.minimumHeightM>=15);
  const before=r.trace.findLast(t=>t.timeS<=event.timeBracketS[0]+1e-9);assert.ok(before.clearance.marginM<0);
  assert.ok(r.state.timeS-event.timeBracketS[1]>=.5-1e-8);assert.ok(r.clearance.cleared);
  const last3=r.trace.filter(t=>t.timeS>=r.state.timeS-3);
  assert.ok(last3.every(t=>t.climbRateMs>=.5&&t.airspeedMs>=13&&t.airspeedMs<=17&&t.gammaDeg>=4&&t.gammaDeg<=8));
  assert.ok(Math.abs(r.trace.at(-1).gammaDeg-6)<.2);assert.ok(Math.abs(r.trace.at(-1).airspeedMs-15)<.4);
  assert.equal(r.measuredValidation,false);
});
test('climb: full trace respects actuator slew, energy, aerodynamic bounds and straight corridor',()=>{
  const r=coarse;assert.ok(r?.ok);let energy=0;
  for(let i=1;i<r.trace.length;i++){
    const a=r.trace[i-1],b=r.trace[i];
    for(const [k,l] of Object.entries(ACTUATOR_LIMITS)){assert.ok(b.actuators[k]>=l.min&&b.actuators[k]<=l.max);assert.ok(Math.abs(b.actuators[k]-a.actuators[k])<=l.rate*(b.timeS-a.timeS)+1e-9);}
    energy+=batteryEnergyIncrementWh(model.takeoff,a.actuators,b.command.requested,.01);near(energy,b.energyWh,1e-9);
    if(b.phase==='climb'){
      assert.equal(b.air.calibrationWeight,1);assert.ok(b.clearance.minimumHeightM>0);
      assert.ok(Math.abs(b.bankDeg)<=3&&Math.abs(b.headingDeg)<=3&&Math.abs(b.state.positionWorldM[1])<=2);
      assert.ok(b.propulsion.electricalPowerW<=350);assert.ok(b.state.positionWorldM[0]<=400);
      near(Math.hypot(...b.state.orientationBodyToWorld),1,1e-12);
    }
  }
});
test('climb: three airborne timestep refinements agree on clearance and terminal motion',()=>{
  const runs=[.00125,.000625].map(airStepS=>runCalmClimb(model,{airStepS}));
  for(const r of runs)assert.ok(r.ok,r.reason);
  const finest=runs.at(-1);
  for(const r of [coarse,runs[0]]){
    near(r.clearanceEvent.timeBracketS[1],finest.clearanceEvent.timeBracketS[1],.02);
    near(r.clearanceEvent.positionWorldM[0],finest.clearanceEvent.positionWorldM[0],.05);
    r.state.positionWorldM.forEach((v,i)=>near(v,finest.state.positionWorldM[i],.02));
    r.state.angularVelocityBodyRadS.forEach((v,i)=>near(v,finest.state.angularVelocityBodyRadS[i],.002));
  }
});
test('climb: insufficient duration and no power cannot report clearance success',()=>{
  for(const [m,maxTimeS] of [[model,4],[createCalmClimb(calibrated,{powerLimitW:0}),2]]){
    const r=runCalmClimb(m,{maxTimeS});assert.equal(r.ok,false);assert.match(r.reason,/Time limit/);assert.equal(r.clearanceEvent,null);assert.equal(r.clearance.cleared,false);assert.ok(r.state.timeS<=maxTimeS+1e-8);
  }
});
test('climb: guidance corrects speed and path errors without changing physical state',()=>{
  const make=(speed,gamma)=>state({velocityWorldMs:[speed*Math.cos(gamma),0,-speed*Math.sin(gamma)]});
  const s=make(15,.1),before=JSON.stringify(s);
  assert.ok(climbGuidance(model,make(13,.1)).throttle>climbGuidance(model,make(17,.1)).throttle);
  // Compare inside the alpha-command bounds; outside them the pitch target
  // must follow the actual flight path to avoid an unsupported angle of attack.
  assert.ok(climbGuidance(model,make(15,.09)).pitchTargetDeg>climbGuidance(model,make(15,.11)).pitchTargetDeg);
  climbGuidance(model,s);assert.equal(JSON.stringify(s),before);
  assert.throws(()=>climbGuidance(model,s,{path:NaN,speed:0}));
});
test('climb: unknown scenarios and invalid integration/guidance settings fail explicitly',()=>{
  for(const options of [{windMs:2},{payloadKg:.2},{airStepS:0},{airStepS:.01},{maxTimeS:Infinity},{stopAfter:'orbit'}])assert.throws(()=>runCalmClimb(model,options));
  assert.throws(()=>takeoffCommand(model.takeoff,state(),{},'accelerate',{pitchTargetDeg:3,throttle:.5}),/Unsupported airborne guidance/);
});
