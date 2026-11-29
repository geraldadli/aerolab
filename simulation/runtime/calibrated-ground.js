// Next development bench; production and the first stage 1D bench are preserved.
import {createCalibratedAir,calibratedAirLoads} from './calibrated-air.js';
import {createCalibratedGear,parkedTrainerState} from './calibrated-gear.js';
import {wheelContactLoads,stepWithWheelContacts} from './wheel-contact.js';
import {freeze,add} from './ground-math.js';
export const CALIBRATED_GROUND_VERSION='trainer-ground-calibrated-1';
const known=new WeakSet();
export function createCalibratedGround(trainer,data,gearTargets={}){
  const model=freeze({version:CALIBRATED_GROUND_VERSION,body:trainer.body,air:createCalibratedAir(trainer,data),
    gearProfile:createCalibratedGear(trainer,gearTargets),gravityMs2:9.80665});known.add(model);return model;
}
export function initializeCalibratedGround(model,runwayDownM=0){
  if(!known.has(model))throw new TypeError('Use createCalibratedGround.');return parkedTrainerState(model.gearProfile,runwayDownM);
}
export function calibratedGroundLoads(model,state,environment,controls,runwayDownM=0){
  if(!known.has(model))throw new TypeError('Use createCalibratedGround.');
  const air=calibratedAirLoads(model.air,state,environment,controls),wheel=wheelContactLoads(model.gearProfile.gear,state,runwayDownM);
  return {forceBodyN:air.forceBodyN,forceWorldN:add(wheel.forceWorldN,[0,0,model.body.massKg*model.gravityMs2]),
    momentBodyNm:add(air.momentBodyNm,wheel.momentBodyNm),air,wheel};
}
export function stepCalibratedGround(model,state,dtS,environment,controls,options={}){
  if(!known.has(model))throw new TypeError('Use createCalibratedGround.');
  const result=stepWithWheelContacts(model.body,model.gearProfile.gear,state,dtS,s=>{
    const air=calibratedAirLoads(model.air,s,environment,controls);
    return {forceBodyN:air.forceBodyN,momentBodyNm:air.momentBodyNm,forceWorldN:[0,0,model.body.massKg*model.gravityMs2]};
  },options);
  return {...result,loads:calibratedGroundLoads(model,result.state,environment,controls,options.runwayDownM??0),
    modelVersion:model.version,gearTargets:model.gearProfile.targets,measuredValidation:false,status:'development-only'};
}
