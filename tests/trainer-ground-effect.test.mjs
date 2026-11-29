import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createTrainerGroundEffect,applyTrainerGroundEffect} from '../simulation/runtime/trainer-ground-effect.js';

const read = file=>JSON.parse(readFileSync(new URL(file,import.meta.url),'utf8'));
const ranking = read('../docs/trainer-climb-limit-ranking.json');
const aircraft = ranking.candidates.find(c=>c.id===ranking.winner).model;
const table = read('../simulation/data/trainer-ground-effect-v1.json');
const model = createTrainerGroundEffect(aircraft,table);
const environment = {densityKgM3:1.225,windWorldMs:[0,0,0]};
const cos = Math.cos(4*Math.PI/180), sin = Math.sin(4*Math.PI/180);
const base = {calibrationWeight:1,conditions:{alphaDeg:4},airspeedMs:12,
  forceBodyN:[-2*cos+10*sin,0,-2*sin-10*cos],momentBodyNm:[0,.4,0],coefficients:Array(6).fill(0)};
const state = height=>({timeS:0,positionWorldM:[0,0,-height-model.pointBodyM[2]],
  velocityWorldMs:[12*cos,0,12*sin],orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0]});
const near = (a,b)=>assert.ok(Math.abs(a-b)<1e-12,`${a} != ${b}`);

test('ground effect strengthens lift and reduces induced drag as the wing approaches the runway',()=>{
  const close = applyTrainerGroundEffect(model,state(.1*model.projectedSpanM),environment,base);
  const farther = applyTrainerGroundEffect(model,state(.5*model.projectedSpanM),environment,base);
  assert.ok(close.groundEffect.liftDeltaN>farther.groundEffect.liftDeltaN && farther.groundEffect.liftDeltaN>0);
  assert.ok(close.groundEffect.dragDeltaN<farther.groundEffect.dragDeltaN && farther.groundEffect.dragDeltaN<0);
  near(close.dragN,2+close.groundEffect.dragDeltaN);
  const [dx,,dz] = close.forceBodyN.map((force,i)=>force-base.forceBodyN[i]);
  near(close.momentBodyNm[1]-.4,model.pointBodyM[2]*dx-model.pointBodyM[0]*dz);
  const qS = .5*environment.densityKgM3*12**2*model.wingAreaM2;
  near(close.coefficients[2]*qS,close.forceBodyN[2]);
  near(close.coefficients[4]*qS*model.chordM,close.momentBodyNm[1]);
  assert.equal(close.calibrationWeight,1);
});

test('height is measured at the pitched wing and the force returns exactly to free air',()=>{
  const height = .3;
  const theta = 10*Math.PI/180;
  const pitched = {...state(height),orientationBodyToWorld:[Math.cos(theta/2),0,Math.sin(theta/2),0]};
  const [, , z] = pitched.positionWorldM;
  const [rx,,rz] = model.pointBodyM;
  const result = applyTrainerGroundEffect(model,pitched,environment,base);
  near(result.groundEffect.heightM,-z+rx*Math.sin(theta)-rz*Math.cos(theta));
  assert.equal(applyTrainerGroundEffect(model,state(3*model.projectedSpanM),environment,base),base);
  const fallback = {...base,calibrationWeight:0,conditions:null};
  assert.equal(applyTrainerGroundEffect(model,state(height),environment,fallback),fallback);
  const faded = applyTrainerGroundEffect(model,state(height),environment,{...base,calibrationWeight:.5});
  near(faded.groundEffect.liftDeltaN,
    .5*applyTrainerGroundEffect(model,state(height),environment,base).groundEffect.liftDeltaN);
});

test('unsupported height and mismatched aircraft or correction tables are rejected',()=>{
  assert.throws(()=>applyTrainerGroundEffect(model,state(.01),environment,base),/below the supported/);
  assert.throws(()=>createTrainerGroundEffect({...aircraft,spanM:4},table),/must match/);
  assert.throws(()=>createTrainerGroundEffect(aircraft,{...table,heightTable:table.heightTable.toReversed()}),/increasing height/);
});
