import test from 'node:test';
import assert from 'node:assert/strict';
import {WIND_COMPENSATION,updateWindCompensation} from '../simulation/runtime/wind-compensation.js';
import {COMPENSATED_PATH_GUIDANCE,returnToPathCommand} from '../simulation/runtime/path-guidance.js';
import {createCalmClimb} from '../simulation/runtime/calm-climb.js';
import {calibrated} from './helpers/calibration-cases.mjs';
import {state} from './helpers/ground-cases.mjs';
const rad=Math.PI/180,near=(a,b)=>assert.ok(Math.abs(a-b)<1e-12,`${a} != ${b}`),update=(b,y,raw=0,status={},dt=.01)=>updateWindCompensation(b,y,raw,status,dt);
test('wind trim: integrate signed position error with independent constant-error solution',()=>{
  let b=0;for(let i=0;i<100;i++)b=update(b,.05).biasRad;
  near(b,-WIND_COMPENSATION.integralGainRadPerMs*.05);
  near(update(0,.05).biasRad,-update(0,-.05).biasRad);
  near(update(.01,0).biasRad,.01);assert.ok(Object.isFrozen(WIND_COMPENSATION));
});
test('wind trim: hard bias and slew bounds discard excess rather than storing hidden windup',()=>{
  let b=0;
  for(let i=0;i<1000;i++){const n=update(b,100);assert.ok(Math.abs(n.biasRad-b)<=rad*.01+1e-12);assert.ok(Math.abs(n.biasDeg)<=3+1e-12);b=n.biasRad;}
  near(b,-3*rad);const reversed=update(b,-100);assert.ok(reversed.biasRad>b);assert.ok(reversed.rateLimited);
});
test('wind trim: clipped bank request prevents outward accumulation and allows inward correction',()=>{
  near(update(0,-1,2).biasRad,0);near(update(0,1,-2).biasRad,0);
  assert.ok(update(.01,1,2).biasRad<.01);assert.ok(update(-.01,-1,-2).biasRad>-.01);
});
test('wind trim: actuator saturation or lag blocks buildup but permits unwinding only to zero',()=>{
  for(const status of [{saturated:{aileronDeg:true}},{rateLimited:{rudderDeg:true}}]){
    near(update(0,-1,0,status).biasRad,0);near(update(.01,-1,0,status).biasRad,.01);
    assert.ok(update(.01,1,0,status).biasRad<.01);
    near(update(.00001,100,0,status).biasRad,0);
  }
  assert.ok(update(0,-1,0,{rateLimited:{throttle:true}}).biasRad>0);
});
test('wind trim: invalid state and timing reject',()=>{
  for(const args of [[NaN,0,0,{},.01],[.1,0,0,{},.01],[0,NaN,0,{},.01],[0,0,Infinity,{},.01],[0,0,0,{},0],[0,0,0,{},.2]])assert.throws(()=>updateWindCompensation(...args));
});
test('wind trim: compensated guidance still clamps total bank and never changes physical state',()=>{
  const s=state({positionWorldM:[0,1,-20]}),command={requested:{elevatorDeg:1,throttle:.3},targetAeroMomentBodyNm:[0,0,0]},before=JSON.stringify({s,command});
  const result=returnToPathCommand(calibrated.body,9.80665,4,s,command,-3*rad,COMPENSATED_PATH_GUIDANCE);
  assert.equal(result.pathGuidance.bankTargetDeg,-2);assert.ok(result.pathGuidance.rawBankTargetDeg<-2);
  assert.equal(JSON.stringify({s,command}),before);
});
test('wind trim: default and previous model selections are explicit and incompatible options reject',()=>{
  assert.equal(createCalmClimb(calibrated).version,'trainer-calm-climb-4');
  assert.equal(createCalmClimb(calibrated,{steadyWindCompensation:false}).version,'trainer-calm-climb-3');
  for(const opts of [{steadyWindCompensation:1},{returnToPath:false,steadyWindCompensation:true},{lateralAllocation:'legacy',steadyWindCompensation:true}])assert.throws(()=>createCalmClimb(calibrated,opts));
});
