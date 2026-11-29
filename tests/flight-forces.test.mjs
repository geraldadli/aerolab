import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {flightForces,G,conditions,trim} from '../dist/flight-physics.js';
const data=JSON.parse(readFileSync(new URL('../dist/aircraft-data/trainer-v1.json',import.meta.url)));
const frame={timeS:0,heightM:0,distanceM:0,groundspeedMs:0,airspeedMs:0,pitchDeg:0,alphaDeg:0,elevatorDeg:0};
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);
test('stationary takeoff has finite static thrust, zero lift/drag, and downward weight',()=>{
 const [lift,drag,thrust,weight]=flightForces(data,{},frame);
 near(lift.newtons,0);near(drag.newtons,0);assert.ok(thrust.newtons>0);
 near(weight.vector[2],-data.model.emptyMassKg*G);near(thrust.vector[2],0);
});
test('lift and drag use airflow axes, thrust uses body pitch, weight uses world vertical',()=>{
 const gamma=5*Math.PI/180,theta=10*Math.PI/180;
 const forces=flightForces(data,{}, {...frame,airspeedMs:12,groundspeedMs:12*Math.cos(gamma),pitchDeg:10,alphaDeg:5,elevatorDeg:-5});
 const [l,d,t,w]=forces;
 near(l.vector[0]*Math.cos(gamma)+l.vector[2]*Math.sin(gamma),0);
 near(d.vector[0],-d.newtons*Math.cos(gamma));near(d.vector[2],-d.newtons*Math.sin(gamma));
 near(t.vector[0],t.newtons*Math.cos(theta));near(t.vector[2],t.newtons*Math.sin(theta));near(w.vector[0],0);
 for(const f of forces)near(Math.hypot(...f.vector),Math.abs(f.newtons));
});
test('payload changes weight by mass times gravity and heat reduces static thrust',()=>{
 const base=flightForces(data,{},frame),heavy=flightForces(data,{payloadKg:1},frame),hot=flightForces(data,{temperatureC:40},frame);
 near(heavy[3].newtons-base[3].newtons,G);assert.ok(hot[2].newtons<base[2].newtons);
});
test('displayed aero forces agree with the balanced solver and handle initial tailwind',()=>{
 const c=conditions(),b=trim(data,c),forces=flightForces(data,c,{...frame,airspeedMs:15,groundspeedMs:15,pitchDeg:b.alphaDeg,alphaDeg:b.alphaDeg,elevatorDeg:b.elevatorDeg});
 near(forces[0].newtons,b.liftN);near(forces[1].newtons,b.dragN);
 const reverse=flightForces(data,{headwindMs:-4},{...frame,airspeedMs:4});
 near(reverse[0].newtons,0);assert.ok(reverse[1].vector[0]>0);
});
