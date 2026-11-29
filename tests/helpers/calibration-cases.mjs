import {readFileSync} from 'node:fs';
import {trainer,environment,controls} from './ground-cases.mjs';
import {createCalibratedGround,initializeCalibratedGround} from '../../simulation/runtime/calibrated-ground.js';
import {calibratedAirLoads} from '../../simulation/runtime/calibrated-air.js';
import {stepWithWheelContacts} from '../../simulation/runtime/wheel-contact.js';
export const data=JSON.parse(readFileSync(new URL('../../simulation/data/trainer-low-re-v1.json',import.meta.url)));
export const calibrated=createCalibratedGround(trainer,data);
// An explicit 5 N CG force is a numerical acceleration fixture, NOT a motor map,
// thrust calibration or takeoff controller. Stop before rotation/liftoff.
export function accelerationProbe(maxSubstepS=.0005){
  let s=initializeCalibratedGround(calibrated),partialSteps=0,fullSteps=0,minimumWheelLoadN=Infinity,peakPitchRateRadS=0;
  const samples=[];
  for(let i=0;i<600&&s.velocityWorldMs[0]<8.5;i++){
    const r=stepWithWheelContacts(calibrated.body,calibrated.gearProfile.gear,s,.01,stage=>{
      const air=calibratedAirLoads(calibrated.air,stage,environment,controls);
      return {forceBodyN:air.forceBodyN.map((v,k)=>v+(k===0?5:0)),momentBodyNm:air.momentBodyNm,forceWorldN:[0,0,2.2*9.80665]};
    },{maxSubstepS});
    s=r.state;const air=calibratedAirLoads(calibrated.air,s,environment,controls);
    if(air.calibrationWeight===1)fullSteps++;else partialSteps++;
    minimumWheelLoadN=Math.min(minimumWheelLoadN,...r.contact.contacts.map(c=>c.normalN));peakPitchRateRadS=Math.max(peakPitchRateRadS,Math.abs(s.angularVelocityBodyRadS[1]));
    if(i%50===0)samples.push({timeS:s.timeS,speedMs:s.velocityWorldMs[0],regime:air.regime,calibrationWeight:air.calibrationWeight});
  }
  return {state:s,partialSteps,fullSteps,minimumWheelLoadN,peakPitchRateRadS,samples,
    scope:'Synthetic 5 N forward CG force; no propulsion validation, controller, rotation or takeoff claim.'};
}
