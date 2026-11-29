import assert from 'node:assert/strict';
import { copyFileSync, readFileSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { prepare } from './run-trainer-span-search.mjs';

// Build a private solver for the payload study and retain the fixed-CG replay entry points.
export function preparePayloadRuntime(directory, { lateThrottle, rotationThrottle, elevatorAssistDeg },
  { offsetStudy = false, airflowAudit = false } = {}) {
  const runtime = prepare(path.resolve(directory), true);
  copyFileSync(fileURLToPath(new URL('../simulation/trainer-payload.mjs', import.meta.url)), path.join(runtime, '..', 'trainer-payload.mjs'));
  function edit(name, substitutions) {
    const file = path.join(runtime, name + '.js');
    let code = readFileSync(file, 'utf8').replaceAll('\r\n', '\n');
    for (const [before, after, count = 1] of substitutions) {
      assert.equal(code.split(before).length - 1, count, `Expected payload insertion point in ${name}.`);
      code = code.replaceAll(before, after);
    }
    writeFileSync(file, code);
  }
  if (offsetStudy) {
    // Treat a sampled 6.00 s as on time despite binary clock roundoff.
    edit('crosswind-assessment', [['settleTimeS<=g.settleDeadlineS', 'settleTimeS<=g.settleDeadlineS+1e-8']]);
  }
  if (airflowAudit) {
    // Save the aerodynamic reference sample already evaluated by the ground solver.
    edit('calm-takeoff', [['air:{conditions:v.air.conditions,calibrationWeight:v.air.calibrationWeight,regime:v.air.regime}', 'air:v.air']]);
  }
  edit('trainer-3d', [['function bounded(value,key){', `export function withTrainerPayload(trainer,massProperties){
  requireTrainer(trainer);
  if(trainer.referenceTrainer)throw new TypeError('Use the unloaded trainer as the reference.');
  const referenceOffsetBodyM=trainer.data.model.massProperties.cgBodyM.map((value,i)=>value-massProperties.cgBodyM[i]);
  const loaded=Object.freeze({data:trainer.data,body:createRigidBody(massProperties),
    payloadMassProperties:freezeDeep(structuredClone(massProperties)),referenceTrainer:trainer,
    referenceOffsetBodyM:Object.freeze(referenceOffsetBodyM)});
  known.add(loaded);
  return loaded;
}
function bounded(value,key){`]]);
  edit('calibrated-air', [
    ['import {airRelativeVelocityBody}', 'import {airRelativeVelocityBody,bodyToWorld}'],
    ['add,scale,dot}', 'add,scale,dot,cross}'],
    ['export function calibratedAirLoads(model,state,environment,controls){', `export function calibratedAirLoads(model,state,environment,controls){
  requireModel(model);
  const offset=model.trainer.referenceOffsetBodyM;
  if(!offset)return loadsAtReference(model,state,environment,controls);
  const q=state.orientationBodyToWorld;
  const reference={...state,
    positionWorldM:add(state.positionWorldM,bodyToWorld(q,offset)),
    velocityWorldMs:add(state.velocityWorldMs,bodyToWorld(q,cross(state.angularVelocityBodyRadS,offset)))};
  const result=loadsAtReference(model,reference,environment,controls);
  return {...result,momentBodyNm:add(result.momentBodyNm,cross(offset,result.forceBodyN))};
}
function loadsAtReference(model,state,environment,controls){`]
  ]);
  edit('low-speed-air', [['6*spanScale/chordScale,2,d,2,', '6*spanScale/chordScale,m.geometry.wing[0][4],d,2,', 2]]);
  edit('trainer-propulsion', [['const mp=trainer.data.model.massProperties,', 'const mp=trainer.payloadMassProperties??trainer.data.model.massProperties,']]);
  edit('calibrated-gear', [
    ['import {createState}', "import {settleLongitudinalGear,settleOffsetGear} from '../trainer-payload.mjs';\nimport {createState,bodyToWorld}"],
    ['export function createCalibratedGear(trainer,options={}){', `export function createCalibratedGear(trainer,options={}){
  if(trainer.referenceTrainer){
    const reference=createCalibratedGear(trainer.referenceTrainer,options);
    const offset=trainer.referenceOffsetBodyM;
    const shift=point=>({...point,offsetBodyM:point.offsetBodyM.map((value,i)=>value+offset[i])});
    const gear=createWheelContacts({...reference.gear,
      wheels:reference.gear.wheels.map(shift),guards:reference.gear.guards.map(shift)});
    const result=freeze({...reference,massKg:trainer.body.massKg,gear,referenceOffsetBodyM:offset});
    known.add(result);
    return result;
  }`],
    ['  return createState({timeS:0,positionWorldM:[0,0,runwayDownM-', `  if(profile.referenceOffsetBodyM){
    const settle=profile.referenceOffsetBodyM[1]===0?settleLongitudinalGear:settleOffsetGear;
    const {attitude,positionWorldM}=settle(profile.gear.wheels,profile.massKg,runwayDownM);
    const referenceOffsetWorld=bodyToWorld(attitude,profile.referenceOffsetBodyM);
    for(let i=0;i<2;i++)positionWorldM[i]-=referenceOffsetWorld[i];
    return createState({timeS:0,positionWorldM,orientationBodyToWorld:attitude,velocityWorldMs:[0,0,0],angularVelocityBodyRadS:[0,0,0]});
  }
  return createState({timeS:0,positionWorldM:[0,0,runwayDownM-`]
  ]);
  edit('aircraft-clearance', [
    ['  const envelope=freeze({version:CLEARANCE_VERSION,parts,cgBodyM:[...cg],', `  const offset=trainer.referenceOffsetBodyM;
  const shiftedParts=offset?parts.map(part=>({...part,centerBodyM:part.centerBodyM.map((v,i)=>v+offset[i])})):parts;
  const envelope=freeze({version:CLEARANCE_VERSION,parts:shiftedParts,cgBodyM:[...(trainer.payloadMassProperties?.cgBodyM??cg)],`]
  ]);
  edit('calm-takeoff', [
    ['rotationThrottle:.45,', `rotationThrottle:${rotationThrottle},`],
    ['  if(guidance)requested.throttle=guidance.throttle;', `  if(guidance)requested.throttle=guidance.throttle;
  if(phase==='accelerate')requested.throttle=1-(1-${lateThrottle})*clamp((v.speed-5)/5.5,0,1);`],
    ['  if(v.speed>=c.lateralControlEnableMs){', `  if(phase==='rotate'){
    const pitchRateFraction=w[1]*model.bench.air.trainer.data.model.chordM/(2*v.speed*.003);
    requested.elevatorDeg+=${elevatorAssistDeg}*clamp((.72-pitchRateFraction)/.37,0,1);
  }
  if(v.speed>=c.lateralControlEnableMs){`]
  ]);
  return runtime;
}
