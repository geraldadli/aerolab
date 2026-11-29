// A declared external moment pulse, not a wind/gust or sensor-error model.
import {freeze} from './ground-math.js';
export const DISTURBANCE_VERSION='trainer-climb-moment-pulse-1';
export function createClimbDisturbance(body,input){
  const keys=['axis','sign','startS','durationS','peakAngularAccelerationRadS2'];
  if(!input||Object.keys(input).some(k=>!keys.includes(k)))throw new TypeError('Unsupported disturbance settings.');
  const {axis,sign,startS=6.5,durationS=.5,peakAngularAccelerationRadS2=.5}=input;
  if(!['roll','pitch','yaw'].includes(axis)||![-1,1].includes(sign))throw new RangeError('Choose a roll, pitch or yaw pulse with sign -1 or +1.');
  if(!Number.isFinite(startS)||startS<6.3||startS>10||!Number.isFinite(durationS)||durationS<.1||durationS>1||!Number.isFinite(peakAngularAccelerationRadS2)||peakAngularAccelerationRadS2<=0||peakAngularAccelerationRadS2>1)throw new RangeError('Unsupported disturbance timing or size.');
  const index=['roll','pitch','yaw'].indexOf(axis),inertia=body?.inertiaBodyKgM2?.[index]?.[index];
  if(!Number.isFinite(inertia)||inertia<=0)throw new TypeError('Valid trainer inertia required.');
  const peakMomentBodyNm=[0,0,0];peakMomentBodyNm[index]=sign*inertia*peakAngularAccelerationRadS2;
  return freeze({version:DISTURBANCE_VERSION,axis,sign,startS,durationS,endS:startS+durationS,peakAngularAccelerationRadS2,peakMomentBodyNm,
    evidence:'External body-axis sin-squared torque pulse. Size uses diagonal inertia as a nominal acceleration scale; coupled aircraft response is calculated, not prescribed.'});
}
export function disturbanceMomentBodyNm(pulse,timeS){
  if(!Number.isFinite(timeS))throw new TypeError('Finite pulse time required.');
  if(!pulse||timeS<=pulse.startS||timeS>=pulse.endS)return [0,0,0];
  const shape=Math.sin(Math.PI*(timeS-pulse.startS)/pulse.durationS)**2;
  return pulse.peakMomentBodyNm.map(v=>v*shape);
}
export function disturbanceImpulseBodyNms(pulse,timeS){
  if(!Number.isFinite(timeS))throw new TypeError('Finite pulse time required.');
  if(!pulse)return [0,0,0];
  const t=Math.max(0,Math.min(pulse.durationS,timeS-pulse.startS));
  const integral=t/2-pulse.durationS*Math.sin(2*Math.PI*t/pulse.durationS)/(4*Math.PI);
  return pulse.peakMomentBodyNm.map(v=>v*integral);
}
