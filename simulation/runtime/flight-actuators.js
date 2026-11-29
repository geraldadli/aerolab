import {freeze,finite} from './ground-math.js';
export const ACTUATOR_VERSION='trainer-rate-limits-1';
export const ACTUATOR_LIMITS=freeze({elevatorDeg:{min:-12,max:5,rate:45},aileronDeg:{min:-4,max:4,rate:60},rudderDeg:{min:-4,max:4,rate:60},throttle:{min:0,max:1,rate:.6}});
export function createActuatorState(input={elevatorDeg:0,aileronDeg:0,rudderDeg:0,throttle:0}){
  const out={};for(const [key,l] of Object.entries(ACTUATOR_LIMITS)){
    const v=finite(input[key],key);if(v<l.min||v>l.max)throw new RangeError(`Invalid achieved ${key}.`);out[key]=v;
  }return freeze(out);
}
export function actuatorRamp(initial,requested,elapsedS){
  const start=createActuatorState(initial);finite(elapsedS,'Actuator elapsed time');
  if(elapsedS<0||elapsedS>1)throw new RangeError('Actuator ramp duration must be 0–1 s.');
  const achieved={},limited={},saturated={},rateLimited={},integrals={};
  for(const [key,l] of Object.entries(ACTUATOR_LIMITS)){
    const command=finite(requested?.[key],`Requested ${key}`),target=Math.max(l.min,Math.min(l.max,command)),delta=target-start[key];
    const sign=Math.sign(delta),rampTime=Math.min(elapsedS,Math.abs(delta)/l.rate);
    achieved[key]=elapsedS>=Math.abs(delta)/l.rate?target:start[key]+sign*l.rate*rampTime;limited[key]=target;saturated[key]=target!==command;
    rateLimited[key]=Math.abs(delta)>l.rate*elapsedS;
    integrals[key]=start[key]*rampTime+.5*sign*l.rate*rampTime*rampTime+target*(elapsedS-rampTime);
  }
  return {achieved:createActuatorState(achieved),limited,saturated,rateLimited,integrals,requested:{...requested},version:ACTUATOR_VERSION};
}
