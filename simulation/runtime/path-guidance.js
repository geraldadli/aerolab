// Fixed straight runway centreline: world y=0, forward x. No pulse knowledge.
import {eulerFromQuaternion} from './rigid-body.js';
// Initial feedback design uses y''≈g*bank and the existing roll servo. A 1.2/s
// repeated-pole approximation yields these gains; the nonlinear flight tests,
// not that approximation, determine acceptance.
export const PATH_GUIDANCE=Object.freeze({version:'trainer-path-guidance-1',targetCrossTrackM:0,positionGain:.5184,velocityGain:1.728,bankFeedbackGain:1.16,rollRateFeedbackS:.45,maxBankTargetDeg:2});
// Fifth-order small-angle feedback design includes the new trim integrator.
// Keep the original profile available for exact replay of the previous controller.
export const COMPENSATED_PATH_GUIDANCE=Object.freeze({...PATH_GUIDANCE,version:'trainer-path-guidance-2',positionGain:2.592,velocityGain:4.32,bankFeedbackGain:2.6,rollRateFeedbackS:.75});
export function returnToPathCommand(body,gravityMs2,rollAttitudeGain,state,command,biasRad=0,profile=PATH_GUIDANCE){
  if(![PATH_GUIDANCE,COMPENSATED_PATH_GUIDANCE].includes(profile)||!Number.isFinite(biasRad)||Math.abs(biasRad)>3*Math.PI/180+1e-12)throw new RangeError('Unsupported path profile or trim bias.');
  const y=state.positionWorldM[1],vy=state.velocityWorldMs[1],c=profile;
  if(![y,vy,gravityMs2,rollAttitudeGain].every(Number.isFinite)||gravityMs2<=0||rollAttitudeGain<=0)throw new RangeError('Finite path state and positive gravity/gain required.');
  const requestedAccelerationMs2=-c.positionGain*(y-c.targetCrossTrackM)-c.velocityGain*vy;
  const roll=eulerFromQuaternion(state.orientationBodyToWorld)[0],p=state.angularVelocityBodyRadS[0];
  if(![roll,p].every(Number.isFinite))throw new RangeError('Finite roll state required.');
  const rawBank=Math.atan(requestedAccelerationMs2/gravityMs2)-c.bankFeedbackGain*roll-c.rollRateFeedbackS*p+biasRad,limit=c.maxBankTargetDeg*Math.PI/180;
  const bankTargetRad=Math.max(-limit,Math.min(limit,rawBank));
  // Existing roll feedback already requests -Kphi*phi-Kp*p. Add Kphi*target.
  // Full inertia column includes the coupled yaw moment, preserving its target acceleration.
  const deltaAcceleration=rollAttitudeGain*bankTargetRad;
  return {...command,targetAeroMomentBodyNm:command.targetAeroMomentBodyNm.map((v,i)=>v+body.inertiaBodyKgM2[i][0]*deltaAcceleration),
    pathGuidance:{version:c.version,crossTrackM:y-c.targetCrossTrackM,lateralVelocityMs:vy,bankTargetDeg:bankTargetRad*180/Math.PI,limited:Math.abs(rawBank)>limit,...(profile===COMPENSATED_PATH_GUIDANCE?{rawBankTargetDeg:rawBank*180/Math.PI,biasDeg:biasRad*180/Math.PI}:{})}};
}
