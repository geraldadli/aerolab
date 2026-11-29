import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {G,DEFAULTS,conditions,atmosphere,coefficients,trim,takeoff,availableThrust,electricalPowerForThrust} from '../dist/flight-physics.js';
const data=JSON.parse(readFileSync(new URL('../dist/aircraft-data/trainer-v1.json',import.meta.url),'utf8'));
const references=JSON.parse(readFileSync(new URL('./fixtures/aircraft-reference.json',import.meta.url),'utf8'));
const near=(a,b,tolerance,label='')=>assert.ok(Math.abs(a-b)<=tolerance,`${label}: ${a} versus ${b}, tolerance ${tolerance}`);

test('mass, balance point, source provenance and whole-aircraft geometry are reproducible',()=>{
  const m=data.model;
  near(m.components.reduce((s,c)=>s+c.mass,0),m.emptyMassKg,1e-12);
  near(m.components.reduce((s,c)=>s+c.mass*c.x,0)/m.emptyMassKg,m.cgM[0],1e-12);
  for(const key of ['wing','fuselage','horizontalTail','verticalTail'])assert.ok(m.geometry[key].length>=2);
  assert.ok(m.pitchDampingCmq<0);assert.ok(m.pitchInertiaKgM2>0);
  const hash=createHash('sha256').update(readFileSync(new URL('../simulation/aircraft_model.py',import.meta.url))).digest('hex');
  assert.equal(data.provenance.modelSourceSha256,hash);assert.equal(references.modelSourceSha256,hash);
  for(const name of ['aircraft_model.py','generate_aircraft.py'])assert.equal(readFileSync(new URL('../simulation/'+name,import.meta.url),'utf8'),readFileSync(new URL('../dist/aircraft-data/'+name,import.meta.url),'utf8'));
  assert.equal(data.provenance.aerosandboxVersion,'4.2.10');
});
test('atmosphere matches sea-level reference and reacts independently to heat and elevation',()=>{
  const air=atmosphere(0,15);near(air.density,1.225,1e-5);near(air.pressurePa,101325,1e-8);
  assert.ok(atmosphere(0,40).density<air.density);assert.ok(atmosphere(2000,15).density<air.density);
  near(atmosphere(2000,15).pressurePa,79495.2,1);assert.ok(atmosphere(0,40).viscosity>air.viscosity);
});
test('off-grid interpolation agrees with direct AeroSandbox at independent flight-envelope points',()=>{
  for(const ref of references.cases){const r=coefficients(data,ref.reynolds,ref.alphaDeg,ref.elevatorDeg);
    near(r.CL,ref.CL,.012,'CL');near(r.CD-data.model.gearDragCoefficient,ref.CD,.0015,'CD');near(r.Cm,ref.Cm,.003,'Cm');}
});
test('every grid coefficient is finite, has positive drag, and grid bounds forbid extrapolation',()=>{
  for(const re of data.coefficients)for(const alpha of re)for(const node of alpha){assert.ok(node.every(Number.isFinite));assert.ok(node[1]>0);}
  assert.throws(()=>coefficients(data,9000,4,0),RangeError);
  assert.throws(()=>coefficients(data,200000,15,0),RangeError);
  assert.throws(()=>coefficients(data,200000,4,26),RangeError);
  assert.throws(()=>conditions({temperatureC:NaN}),RangeError);assert.throws(()=>conditions({payloadKg:-1}),RangeError);
});
test('balanced level flight conserves vertical and horizontal forces and pitching moment',()=>{
  for(const input of [{},{payloadKg:1},{altitudeM:3000,temperatureC:40,payloadKg:1.2},{temperatureC:-10,airspeedMs:25}]){
    const c=conditions(input),r=trim(data,c);assert.ok(r.ok);assert.ok(r.poweredFeasible);
    near(r.liftN+r.thrustN*Math.sin(r.alphaDeg*Math.PI/180),(data.model.emptyMassKg+c.payloadKg)*G,1e-5);
    near(r.thrustN*Math.cos(r.alphaDeg*Math.PI/180),r.dragN,1e-9);near(r.pitchMomentNm,0,1e-9);
    assert.ok(Math.abs(r.elevatorDeg)<=25);assert.ok(r.alphaDeg<=12&&r.alphaDeg>=-6);
  }
});
test('wind affects groundspeed, not the balanced flight forces at a fixed airspeed',()=>{
  const base=trim(data,conditions()),wind=trim(data,conditions({headwindMs:5}));
  near(base.motorPowerW,wind.motorPowerW,1e-10);near(base.alphaDeg,wind.alphaDeg,1e-10);
  near(wind.groundspeedMs,base.groundspeedMs-5,1e-10);
});
test('propulsion has finite static thrust and respects installed electrical power',()=>{
  const air=atmosphere(0,15),m=data.model;
  for(const v of [0,5,15,30]){const t=availableThrust(v,air,m);assert.ok(t>0&&Number.isFinite(t));near(electricalPowerForThrust(t,v,air,m),m.maxElectricalPowerW,1e-4);}
  assert.ok(availableThrust(0,air,m)>availableThrust(15,air,m));
});
test('takeoff transitions from ground roll to rotation to flight with finite states',()=>{
  const t=takeoff(data,conditions());assert.ok(t.ok,t.reason);
  assert.ok(t.rotation.timeS<t.liftoff.timeS&&t.liftoff.timeS<t.timeS);
  assert.ok(t.liftoff.distanceM>0&&t.distanceM>t.liftoff.distanceM);
  assert.ok(t.trace.at(-1).heightM>=15);assert.ok(t.trace.every(p=>Object.values(p).every(Number.isFinite)));
  assert.equal(t.trace[0].timeS,0);assert.equal(t.trace[0].airspeedMs,0);assert.equal(t.trace[0].groundspeedMs,0);
  for(const p of t.trace.filter(p=>p.heightM===0))near(p.airspeedMs,p.groundspeedMs,1e-10);
  assert.ok(t.trace.every(p=>Math.abs(p.elevatorDeg)<=25.00001));assert.ok(t.peakAlpha<=12.2);
  near(t.energyWh,(350+5)*t.timeS/3600,1e-9);
});
test('payload, heat, elevation and aligned wind produce physically consistent takeoff comparisons',()=>{
  const t=takeoff(data,conditions());
  for(const input of [{payloadKg:1},{temperatureC:40},{altitudeM:2000},{headwindMs:-4}]){
    const changed=takeoff(data,conditions(input));assert.ok(changed.ok,changed.reason);assert.ok(changed.distanceM>t.distanceM);}
  const headwind=takeoff(data,conditions({headwindMs:5}));assert.ok(headwind.ok);assert.ok(headwind.distanceM<t.distanceM);
  near(headwind.liftoff.airspeedMs,t.liftoff.airspeedMs,.2);
});
test('obstacle clearance does not invent success when distance or power is insufficient',()=>{
  const t=takeoff(data,conditions({availableDistanceM:20}));assert.ok(t.ok);assert.equal(t.fitsDistance,false);assert.ok(t.distanceMarginM<0);
  const weak={...data,model:{...data.model,maxElectricalPowerW:20}};
  assert.equal(takeoff(weak,conditions()).ok,false);
  assert.equal(trim(data,conditions({altitudeM:3000,temperatureC:40,payloadKg:1.2,airspeedMs:8})).ok,false);
  const fast=trim(data,conditions({airspeedMs:30}));assert.ok(fast.ok);assert.equal(fast.poweredFeasible,false);
});
test('halving the time step changes obstacle distance by less than 1 percent',()=>{
  for(const input of [{},{headwindMs:-4},{temperatureC:40,altitudeM:3000,payloadKg:1.2}]){
    const c=conditions(input),a=takeoff(data,c,{dt:.02}),b=takeoff(data,c,{dt:.01});
    assert.ok(a.ok&&b.ok);near(a.distanceM/b.distanceM,1,.01);near(a.liftoff.distanceM/b.liftoff.distanceM,1,.025);
  }
});
test('all environmental corner cases either complete or return an explicit bounded-model failure',()=>{
  for(const temperatureC of [-10,40])for(const altitudeM of [0,3000])for(const payloadKg of [0,1.2])for(const headwindMs of [-6,8]){
    const t=takeoff(data,conditions({temperatureC,altitudeM,payloadKg,headwindMs}));
    assert.ok(t.ok||t.reason);assert.ok(t.trace.every(p=>Object.values(p).every(Number.isFinite)));
    if(t.ok){assert.ok(t.timeS>0);assert.ok(t.distanceM>0);assert.ok(t.liftoff);}
  }
});
