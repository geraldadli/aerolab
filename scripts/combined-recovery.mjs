import {assessDisturbanceRecovery} from '../simulation/runtime/disturbance-recovery.js';
import {assessPathRecovery} from '../simulation/runtime/path-recovery.js';
import {assessCrosswindClimb} from '../simulation/runtime/crosswind-assessment.js';
import {verifyTrimTrace} from './verify-trim-trace.mjs';
export const COMBINED_CASES=Object.freeze([-.1,.1].flatMap(climbCrosswindMs=>['roll','pitch','yaw'].flatMap(axis=>[-1,1].map(sign=>Object.freeze({id:`wind-${climbCrosswindMs}_${axis}-${sign>0?'positive':'negative'}`,climbCrosswindMs,disturbance:Object.freeze({axis,sign})})))));
export const COMBINED_REFINEMENT_GATES=Object.freeze({peakAttitudeErrorDeg:.02,settleTimeS:.02,pathSettleTimeS:.02,terminalPositionM:.02,terminalRateRadS:.002});
const same=(a,b)=>JSON.stringify(a)===JSON.stringify(b);
export function requireMatchedCombinedReference(reference,run){
  const wind=run?.crosswindExperiment?.crosswindMs,p=run?.disturbance;
  if(![-.1,.1].includes(wind)||reference?.disturbance||reference?.crosswindExperiment?.crosswindMs!==wind)throw new RangeError('Combined recovery requires an undisturbed reference in the same ±0.10 m/s wind.');
  if(!p||!['roll','pitch','yaw'].includes(p.axis)||![-1,1].includes(p.sign)||p.startS!==6.5||p.durationS!==.5||p.endS!==7||p.peakAngularAccelerationRadS2!==.5)throw new RangeError('Combined recovery requires the original pulse timing and strength.');
  const axis=['roll','pitch','yaw'].indexOf(p.axis),inertia=run.baseline?.modelSources?.inertiaBodyKgM2?.[axis]?.[axis];
  if(!Number.isFinite(inertia)||!same(p.peakMomentBodyNm,[0,1,2].map(i=>i===axis?p.sign*inertia*.5:0)))throw new RangeError('Pulse moment does not match the declared trainer inertia.');
  if(!same(run.climbEnvironment?.windWorldMs,[0,wind,0]))throw new RangeError('Declared wind does not match the airflow environment.');
  for(const key of ['modelVersion','controller','pathGuidance','windCompensation','mission','envelope','climbEnvironment','crosswindExperiment','integration'])if(!same(reference[key],run[key]))throw new RangeError(`Mismatched reference ${key}.`);
  if(reference.observationEndS!==15||run.observationEndS!==15||!same(reference.baseline?.modelSources,run.baseline?.modelSources))throw new RangeError('Reference conditions or observation window differ.');
}
export function assessCombinedRecovery(reference,run){
  requireMatchedCombinedReference(reference,run);
  const prefix=r=>r.trace.filter(t=>t.timeS<run.disturbance.startS-1e-8).map(t=>({timeS:t.timeS,state:t.state,actuators:t.actuators,energyWh:t.energyWh,guidanceIntegrals:t.guidanceIntegrals,windCompensation:t.windCompensation}));
  const a=prefix(reference),b=prefix(run),prefixUnchanged=a.length>0&&same(a,b);
  const assessment=assessDisturbanceRecovery(reference,run),pathAssessment=assessPathRecovery(run),compensation=verifyTrimTrace(run);
  const referenceAssessment=assessCrosswindClimb(reference),referenceTrim=verifyTrimTrace(reference),referenceAccepted=referenceAssessment.accepted&&referenceTrim.valid;
  return {accepted:referenceAccepted&&prefixUnchanged&&assessment.accepted&&pathAssessment.accepted&&compensation.valid,referenceAccepted,prefixUnchanged,assessment,pathAssessment,compensation,
    reasons:[...(!referenceAccepted?['Undisturbed windy reference did not pass its flight/path/trim checks.']:[]),...(!prefixUnchanged?['Pre-pulse physical/controller history differs from its reference.']:[]),...assessment.reasons,...(!pathAssessment.accepted?['Absolute centreline recovery failed.']:[]),...(!compensation.valid?['Trim bounds or anti-windup invariant failed.']:[])]};
}
export function compareCombinedRefinement(coarse,fine){
  const timeDifference=(a,b)=>a===null||b===null?(a===b?0:null):Math.abs(a-b);
  const a=coarse.result,b=fine.result;
  const d={id:coarse.id,airStepS:coarse.run.integration.airStepS,peakAttitudeErrorDeg:Math.abs(a.assessment.peakAttitudeErrorDeg-b.assessment.peakAttitudeErrorDeg),
    settleTimeS:timeDifference(a.assessment.settleTimeS,b.assessment.settleTimeS),pathSettleTimeS:timeDifference(a.pathAssessment.settleTimeS,b.pathAssessment.settleTimeS),
    terminalPositionM:Math.max(...coarse.run.state.positionWorldM.map((v,i)=>Math.abs(v-fine.run.state.positionWorldM[i]))),
    terminalRateRadS:Math.max(...coarse.run.state.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-fine.run.state.angularVelocityBodyRadS[i]))),
    classificationAgrees:coarse.run.ok===fine.run.ok&&a.accepted===b.accepted&&a.assessment.accepted===b.assessment.accepted&&a.pathAssessment.accepted===b.pathAssessment.accepted};
  return {...d,passes:d.classificationAgrees&&Object.entries(COMBINED_REFINEMENT_GATES).every(([k,g])=>Number.isFinite(d[k])&&d[k]<=g)};
}
