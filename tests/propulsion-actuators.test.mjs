import test from 'node:test';
import assert from 'node:assert/strict';
import {trainer,state,environment} from './helpers/ground-cases.mjs';
import {createTrainerPropulsion,propulsionLoads} from '../simulation/runtime/trainer-propulsion.js';
import {createActuatorState,actuatorRamp,ACTUATOR_LIMITS} from '../simulation/runtime/flight-actuators.js';
import {quaternionFromEuler,bodyToWorld} from '../simulation/runtime/rigid-body.js';
const near=(a,b,t=1e-9)=>assert.ok(Math.abs(a-b)<=t,`${a} != ${b}; tolerance ${t}`),model=createTrainerPropulsion(trainer);
test('propulsion: static thrust agrees with analytic actuator-disk solution and has finite startup',()=>{
  for(const throttle of [0,1e-12,.1,.5,1]){
    const r=propulsionLoads(model,state(),environment,throttle),area=Math.PI*(.3048/2)**2;
    near(r.thrustN,Math.cbrt((350*throttle*.85*.70)**2*2*1.225*area),1e-7);
    near(r.diskPowerResidualW,0,1e-7);near(r.shaftTorqueNm*r.rpm*Math.PI/30,r.shaftPowerW,1e-9);
    assert.ok(r.thrustN>=0&&r.electricalPowerW<=350&&r.batteryPowerW<=355);
  }
});
test('propulsion: forward speed reduces thrust at fixed power; density and power limits are respected',()=>{
  let previous=Infinity;for(const speed of [0,5,10,20,30]){const r=propulsionLoads(model,state({velocityWorldMs:[speed,0,0]}),environment,1);assert.ok(r.thrustN<previous);previous=r.thrustN;near(r.diskPowerResidualW,0,1e-7);}
  const thin=propulsionLoads(model,state(),{...environment,densityKgM3:.9},1);assert.ok(thin.thrustN<propulsionLoads(model,state(),environment,1).thrustN);
  const limited=propulsionLoads(createTrainerPropulsion(trainer,{powerLimitW:35}),state(),environment,1);near(limited.electricalPowerW,35);assert.ok(limited.powerLimited);
  const off=propulsionLoads(createTrainerPropulsion(trainer,{powerLimitW:0}),state(),environment,1);near(off.thrustN,0);near(off.shaftTorqueNm,0);near(off.rpm,0);
});
test('propulsion: motor offset and shaft reaction give correct body moment and wind-relative speed',()=>{
  const a=propulsionLoads(model,state({velocityWorldMs:[12,0,0]}),environment,1);
  near(a.momentBodyNm[0],-a.shaftTorqueNm);near(a.momentBodyNm[1],.00525*a.thrustN);near(a.momentBodyNm[2],0);
  const q=quaternionFromEuler(.2,.1,.5),wind=[2,-1,.3],v=bodyToWorld(q,[12,0,0]).map((x,i)=>x+wind[i]);
  const b=propulsionLoads(model,state({orientationBodyToWorld:q,velocityWorldMs:v}),{...environment,windWorldMs:wind},1);near(a.thrustN,b.thrustN);
  const rotating=propulsionLoads(model,state({velocityWorldMs:[12,0,0],angularVelocityBodyRadS:[0,.2,0]}),environment,1);near(rotating.axialAirspeedMs,12+.2*.00525);
});
test('propulsion: reverse flow, bad throttle, bad density and invalid rated limits reject',()=>{
  assert.throws(()=>propulsionLoads(model,state({velocityWorldMs:[-1,0,0]}),environment,1));
  for(const throttle of [-1,2,NaN])assert.throws(()=>propulsionLoads(model,state(),environment,throttle));
  assert.throws(()=>propulsionLoads(model,state(),{...environment,densityKgM3:0},1));
  assert.throws(()=>createTrainerPropulsion(trainer,{powerLimitW:351}));
});
test('actuators: requested saturation, finite rates and achieved values are separate',()=>{
  const start=createActuatorState(),request={elevatorDeg:-20,aileronDeg:8,rudderDeg:-8,throttle:2},r=actuatorRamp(start,request,.01);
  near(r.achieved.elevatorDeg,-.45);near(r.achieved.aileronDeg,.6);near(r.achieved.rudderDeg,-.6);near(r.achieved.throttle,.006);
  assert.ok(Object.values(r.saturated).every(Boolean));assert.ok(Object.values(r.rateLimited).every(Boolean));near(start.elevatorDeg,0);near(request.elevatorDeg,-20);
});
test('actuators: arbitrary ramp samples and subdivisions agree, including reaching the target mid-step',()=>{
  const start=createActuatorState(),command={elevatorDeg:.2,aileronDeg:2,rudderDeg:-2,throttle:.004};
  const whole=actuatorRamp(start,command,.02),part=actuatorRamp(start,command,.007),rest=actuatorRamp(part.achieved,command,.013);
  for(const k of Object.keys(ACTUATOR_LIMITS)){near(whole.achieved[k],rest.achieved[k],1e-10);near(whole.integrals[k],part.integrals[k]+rest.integrals[k],1e-10);}
  near(actuatorRamp(start,command,0).achieved.throttle,0);near(actuatorRamp(start,command,.002).achieved.throttle,.0012);
  near(whole.integrals.throttle,.004*(.02-.004/.6/2));
});
test('actuators: corrupt achieved positions or commands never become silent valid controls',()=>{
  assert.throws(()=>createActuatorState({elevatorDeg:9,aileronDeg:0,rudderDeg:0,throttle:0}));
  assert.throws(()=>actuatorRamp(createActuatorState(),{elevatorDeg:NaN},.01));
  assert.throws(()=>actuatorRamp(createActuatorState(),createActuatorState(),-.1));
});
