// Stage 1D development bench. No propulsion, controller or production integration.
import {createLowSpeedAir,lowSpeedAirLoads} from './low-speed-air.js';
import {createTrainerWheelContacts,wheelContactLoads,stepWithWheelContacts} from './wheel-contact.js';
import {add,freeze} from './ground-math.js';
export const TRAINER_GROUND_VERSION='trainer-ground-bench-1';
const known=new WeakSet();
export function createTrainerGround(trainer){
  const model=freeze({version:TRAINER_GROUND_VERSION,air:createLowSpeedAir(trainer),gear:createTrainerWheelContacts(),
    body:trainer.body,gravityMs2:9.80665});known.add(model);return model;
}
function requireModel(model){if(!known.has(model))throw new TypeError('Use createTrainerGround.');}
function airborneLoads(model,state,environment,controls){
  const air=lowSpeedAirLoads(model.air,state,environment,controls);
  return {forceBodyN:air.forceBodyN,forceWorldN:[0,0,model.body.massKg*model.gravityMs2],momentBodyNm:air.momentBodyNm,air};
}
export function trainerGroundLoads(model,state,environment,controls,runwayDownM=0){
  requireModel(model);
  const air=airborneLoads(model,state,environment,controls),wheel=wheelContactLoads(model.gear,state,runwayDownM);
  return {forceBodyN:air.forceBodyN,forceWorldN:add(air.forceWorldN,wheel.forceWorldN),
    momentBodyNm:add(air.momentBodyNm,wheel.momentBodyNm),air:air.air,wheel};
}
export function stepTrainerGround(model,state,dtS,environment,controls,options={}){
  requireModel(model);
  const result=stepWithWheelContacts(model.body,model.gear,state,dtS,s=>airborneLoads(model,s,environment,controls),options);
  const loads=trainerGroundLoads(model,result.state,environment,controls,options.runwayDownM??0);
  return {...result,loads,modelVersion:model.version,aerodynamicRegime:loads.air.regime,
    status:'development-only',limitations:['Assumed low-speed aerodynamics and compliant gear; no measured validation.',
      'No propulsion, steering, braking, actuator response or automatic takeoff.']};
}
