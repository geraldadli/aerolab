import test from 'node:test';
import assert from 'node:assert/strict';
import {calibrated} from './helpers/calibration-cases.mjs';
import {createCalmTakeoff,runCalmTakeoff,batteryEnergyIncrementWh,CALM_ENVIRONMENT} from '../simulation/runtime/calm-takeoff.js';
import {createActuatorState,actuatorRamp,ACTUATOR_LIMITS} from '../simulation/runtime/flight-actuators.js';
const model=createCalmTakeoff(calibrated),near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}; tolerance ${t}`);
const vec=(a,b,t)=>a.forEach((v,i)=>near(v,b[i],t));
let coarse;
test('takeoff stage 1: powered acceleration follows throttle ramp and keeps all wheels supporting the trainer',()=>{
  const r=runCalmTakeoff(model,{stopAfter:'acceleration'});assert.ok(r.ok,r.reason);
  assert.equal(r.phase,'accelerate');assert.equal(r.rotation,null);assert.equal(r.liftoff,null);
  assert.ok(r.trace.at(-1).airspeedMs>=8.5);assert.ok(r.trace.at(-1).contacts.every(c=>c.normalN>0));
  assert.ok(r.trace.some(t=>t.actuators.throttle>0&&t.actuators.throttle<1));
  assert.ok(r.trace.some(t=>Math.abs(t.actuators.aileronDeg)>.1)); // Actual counter-torque control.
});
test('takeoff stage 2: elevator creates nose-wheel separation while main wheels remain loaded',()=>{
  const r=runCalmTakeoff(model,{stopAfter:'rotation'});assert.ok(r.ok,r.reason);
  assert.ok(r.rotation.airspeedMs>=model.controller.rotationSpeedMs);assert.ok(r.rotationEstablished.timeS>r.rotation.timeS);assert.equal(r.liftoff,null);
  const last=r.trace.at(-1);assert.ok(last.pitchDeg>.25);assert.ok(last.actuators.elevatorDeg<0);
  assert.ok(last.contacts.find(c=>c.id==='nose').gapM>.001);assert.ok(last.contacts.some(c=>c.id.startsWith('main')&&c.normalN>0));
});
test('takeoff stage 3: all-wheel separation persists into the declared initial-climb target',()=>{
  coarse=runCalmTakeoff(model);const r=coarse;assert.ok(r.ok,r.reason);assert.ok(r.rotationEstablished.timeS<r.liftoff.timeBracketS[1]);
  assert.ok(r.state.timeS-r.liftoff.timeBracketS[1]>=.25);assert.ok(-r.state.positionWorldM[2]>=.5);assert.ok(r.state.velocityWorldMs[2]<0);
  const last=r.trace.at(-1);assert.ok(last.contacts.every(c=>c.normalN===0&&c.gapM>=.1));
  const post=r.trace.filter(t=>t.timeS>=r.liftoff.timeBracketS[1]);assert.ok(post.every(t=>t.contacts.every(c=>c.normalN===0&&c.gapM>0)));
  assert.ok(r.events.some(e=>e.wheel==='nose'&&e.type==='separation'));assert.equal(r.measuredValidation,false);
});
test('takeoff: achieved positions, rates, energy and aerodynamic support remain bounded throughout the accepted run',()=>{
  const r=coarse;assert.ok(r?.ok);let energy=0;
  for(let i=1;i<r.trace.length;i++){
    const a=r.trace[i-1],b=r.trace[i],dt=b.timeS-a.timeS;
    for(const [k,l] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(b.actuators[k]>=l.min&&b.actuators[k]<=l.max);
      assert.ok(Math.abs(b.actuators[k]-a.actuators[k])<=l.rate*dt+1e-9);
    }
    assert.ok(b.propulsion.electricalPowerW<=350);assert.ok(b.contacts.every(c=>c.normalN>=0));
    if(b.phase!=='accelerate')assert.equal(b.air.calibrationWeight,1);
    energy+=batteryEnergyIncrementWh(model,a.actuators,b.command.requested,.01);near(energy,b.energyWh,1e-10);
  }
  assert.ok(r.diagnostics.calibratedRotation);assert.ok(r.diagnostics.partialAirStages>0);assert.ok(r.energyWh<model.propulsion.usableBatteryWh);
  assert.equal(r.modelSources.massKg,2.2);assert.equal(r.modelSources.trainer.aerosandboxVersion,'4.2.10');assert.equal(r.integration.controllerPeriodS,.01);
});
test('takeoff: three contact substep refinements agree through rotation, liftoff and initial climb',()=>{
  const fine=runCalmTakeoff(model,{maxSubstepS:.00025}),finest=runCalmTakeoff(model,{maxSubstepS:.000125});
  for(const r of [fine,finest])assert.ok(r.ok,r.reason);
  for(const r of [coarse,fine]){
    near(r.liftoff.timeBracketS[1],finest.liftoff.timeBracketS[1],.02);
    assert.ok(Math.abs(r.liftoff.positionWorldM[0]-finest.liftoff.positionWorldM[0])/finest.liftoff.positionWorldM[0]<=.005);
    assert.ok(Math.abs(r.state.positionWorldM[0]-finest.state.positionWorldM[0])/finest.state.positionWorldM[0]<=.005);
    vec(r.state.positionWorldM,finest.state.positionWorldM,.02);vec(r.state.angularVelocityBodyRadS,finest.state.angularVelocityBodyRadS,.002);
  }
});
test('takeoff: no-power and low-power cases fail visibly with a last accepted state and no invented liftoff',()=>{
  for(const powerLimitW of [0,35]){
    const r=runCalmTakeoff(createCalmTakeoff(calibrated,{powerLimitW}),{maxTimeS:2});
    assert.equal(r.ok,false);assert.match(r.reason,/Time limit/);assert.equal(r.liftoff,null);assert.equal(r.rotation,null);
    assert.ok(r.trace.length>1);assert.equal(r.state,r.trace.at(-1).state);
    assert.ok(r.trace.every(t=>t.propulsion.electricalPowerW<=powerLimitW));
    if(powerLimitW===0)assert.ok(r.trace.every(t=>t.propulsion.thrustN===0&&t.propulsion.rpm===0));
  }
});
test('takeoff: unsupported scenarios and integration settings cannot be silently treated as the calm case',()=>{
  assert.throws(()=>runCalmTakeoff(model,{windWorldMs:[2,0,0]}));assert.throws(()=>createCalmTakeoff(calibrated,{payloadKg:.5}));
  assert.throws(()=>runCalmTakeoff(model,{maxSubstepS:.01}));assert.throws(()=>runCalmTakeoff(model,{stopAfter:'15m-clearance'}));
  assert.deepEqual(model.environment,CALM_ENVIRONMENT);assert.ok(Object.isFrozen(model.controller));
});
test('takeoff: battery accounting integrates a power-ceiling crossing inside the throttle ramp',()=>{
  const capped=createCalmTakeoff(calibrated,{powerLimitW:35}),start=createActuatorState({elevatorDeg:0,aileronDeg:0,rudderDeg:0,throttle:.095});
  const command={...start,throttle:1},dt=.02,actual=batteryEnergyIncrementWh(capped,start,command,dt),crossing=(.1-.095)/.6;
  const expected=((33.25+35)/2*crossing+35*(dt-crossing)+5*dt)/3600;near(actual,expected,1e-12);
  const off=createCalmTakeoff(calibrated,{powerLimitW:0});near(batteryEnergyIncrementWh(off,start,command,dt),5*dt/3600);
});
