import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {axialWakeAt,createTrainerInstallation,applyTrainerInstallation} from '../simulation/runtime/trainer-installation.js';
import {createTrainerPropulsion} from '../simulation/runtime/trainer-propulsion.js';

const read = file=>JSON.parse(readFileSync(new URL(file,import.meta.url),'utf8'));
const data = read('../simulation/data/trainer-installation-v1.json');
const ranking = read('../docs/trainer-climb-limit-ranking.json');
const aircraft = ranking.candidates.find(c=>c.id===ranking.winner).model;
const original = read('../simulation/data/trainer-3d-v1.json');
const prop = createTrainerPropulsion({data:original,body:original.model.massProperties});
const env = {densityKgM3:1.225,windWorldMs:[0,0,0]};
const neutral = {elevatorDeg:0,aileronDeg:0,rudderDeg:0,throttle:0};
const state = (height,velocity=[12,0,.65])=>({timeS:0,positionWorldM:[0,0,-height],velocityWorldMs:velocity,
  orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0]});
const baseline = (velocity=[12,0,.65],weight=1)=>({calibrationWeight:weight,airspeedMs:Math.hypot(...velocity),
  forceBodyN:[-2,0,-12],momentBodyNm:[0,0,0]});
const build = (tailGroundEffect,propwash)=>createTrainerInstallation(aircraft,data,prop,{tailGroundEffect,propwash});
const near = (x,y)=>assert.ok(Math.abs(x-y)<1e-12);

test('axial wake conserves ideal tube mass flow from disk to contracted far wake',()=>{
  const r=.1524, u=3, v=10;
  assert.deepEqual(axialWakeAt(0,r,v,u),{speedIncreaseMs:u,radiusM:r});
  assert.deepEqual(axialWakeAt(-.1,r,v,u),{speedIncreaseMs:0,radiusM:r});
  assert.deepEqual(axialWakeAt(1,r,v,0),{speedIncreaseMs:0,radiusM:r});
  assert.throws(()=>axialWakeAt(1,r,-1,u),/Invalid/);
  const far=axialWakeAt(10000,r,v,u);
  assert.ok(Math.abs(far.speedIncreaseMs-2*u)<1e-8);
  for (const x of [.01,.1,1,10000]) {
    const wake=axialWakeAt(x,r,v,u);
    near(wake.radiusM**2*(v+wake.speedIncreaseMs),r*r*(v+u));
  }
});

test('tail correction separates free-air interference from image-wake relief',()=>{
  const model=build(true,false), base=baseline();
  const close=applyTrainerInstallation(model,state(.23),env,neutral,base).installation;
  assert.ok(close.freeDownwashMs>0&&close.nearDownwashMs<close.freeDownwashMs);
  assert.ok(close.tailInterferencePitchNm>0&&close.tailGroundEffectPitchNm<0);
  const far=applyTrainerInstallation(model,state(10),env,neutral,base).installation;
  assert.equal(far.nearDownwashMs,far.freeDownwashMs);
  assert.equal(far.tailGroundEffectPitchNm,0);
  assert.ok(far.tailInterferencePitchNm>0);
});

test('propwash alone retains independent free-air tail and operates even at zero aircraft speed',()=>{
  const model=build(false,true), velocity=[0,0,0], base=baseline(velocity,0);
  const off=applyTrainerInstallation(model,state(.23,velocity),env,neutral,base);
  assert.deepEqual(off.forceBodyN,base.forceBodyN);
  const on=applyTrainerInstallation(model,state(.23,velocity),env,{...neutral,throttle:.7},base);
  assert.ok(on.forceBodyN[2]<off.forceBodyN[2]);
  assert.ok(on.installation.propwashMaxAxialIncreaseMs>0 && on.installation.propwashAffectedAreaM2.horizontalTail>0);
  assert.equal(on.installation.tailGroundEffectPitchNm,0);
  assert.equal(on.installation.tailInterferencePitchNm,0);
  assert.equal(on.installation.freeDownwashMs,0);
  assert.equal(applyTrainerInstallation(build(false,false),state(.23),env,neutral,base),base);
});
