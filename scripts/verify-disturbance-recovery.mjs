import {readFileSync,writeFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {assessDisturbanceRecovery,RECOVERY_GATES} from '../simulation/runtime/disturbance-recovery.js';
import {assessPathRecovery,PATH_RECOVERY_GATES} from '../simulation/runtime/path-recovery.js';
import {verifyTrimTrace} from './verify-trim-trace.mjs';
const root=new URL('../',import.meta.url),model=createCalmClimb(calibrated),observationEndS=15;
const reference=runCalmClimb(model,{observationEndS});
console.log(`Reference: ${reference.ok?'completed':reference.reason}`);
const cases=[];
for(const axis of ['roll','pitch','yaw'])for(const sign of [-1,1]){
  const disturbance={axis,sign},run=runCalmClimb(model,{observationEndS,disturbance}),assessment=assessDisturbanceRecovery(reference,run);
  const prefixUnchanged=run.trace.filter(r=>r.timeS<6.5-1e-8).every((r,i)=>JSON.stringify(r.state)===JSON.stringify(reference.trace[i].state)&&JSON.stringify(r.actuators)===JSON.stringify(reference.trace[i].actuators)&&r.energyWh===reference.trace[i].energyWh);
  const pathAssessment=assessPathRecovery(run);
  cases.push({id:`${axis}-${sign>0?'positive':'negative'}`,disturbance,run,assessment,pathAssessment,compensation:verifyTrimTrace(run),prefixUnchanged});
  console.log(JSON.stringify({id:cases.at(-1).id,flightOk:run.ok,accepted:assessment.accepted,pathAccepted:pathAssessment.accepted,pathSettleS:pathAssessment.settleTimeS,finalCrossTrackM:pathAssessment.final?.crossTrackM,settleS:assessment.settleTimeS,peakDeg:assessment.peakAttitudeErrorDeg,reason:run.reason??assessment.reasons.join(' ')}));
}
const worst=cases.reduce((a,b)=>a.assessment.peakAttitudeErrorDeg>b.assessment.peakAttitudeErrorDeg?a:b);
const failed=cases.find(c=>!c.assessment.recovered);
const slowestPath=cases.reduce((a,b)=>(a.pathAssessment.settleTimeS??Infinity)>(b.pathAssessment.settleTimeS??Infinity)?a:b);
const selected=[...new Set([worst.id,'roll-positive',slowestPath.id,...(failed?[failed.id]:[])])],refinements=[];
for(const airStepS of [.00125,.000625]){
  const fineReference=runCalmClimb(model,{observationEndS,airStepS}),runs=[];
  for(const id of selected){
    const disturbance=cases.find(c=>c.id===id).disturbance,run=runCalmClimb(model,{observationEndS,airStepS,disturbance}),assessment=assessDisturbanceRecovery(fineReference,run);
    const pathAssessment=assessPathRecovery(run);
    runs.push({id,run,assessment,pathAssessment,compensation:verifyTrimTrace(run)});console.log(`Refinement ${airStepS}: ${id}, accepted=${assessment.accepted}, path=${pathAssessment.accepted}, settling=${assessment.settleTimeS}`);
  }
  refinements.push({airStepS,reference:fineReference,runs});
}
const refinementGates={peakAttitudeErrorDeg:.02,settleTimeS:.02,terminalPositionM:.02,terminalRateRadS:.002,pathSettleTimeS:.02};
const differences=selected.flatMap(id=>{
  const finest=refinements.at(-1).runs.find(r=>r.id===id);
  return [cases.find(c=>c.id===id),refinements[0].runs.find(r=>r.id===id)].map(c=>{
    const d={id,airStepS:c.run.integration.airStepS,peakAttitudeErrorDeg:Math.abs(c.assessment.peakAttitudeErrorDeg-finest.assessment.peakAttitudeErrorDeg),
      settleTimeS:c.assessment.settleTimeS===null||finest.assessment.settleTimeS===null?(c.assessment.settleTimeS===finest.assessment.settleTimeS?0:Infinity):Math.abs(c.assessment.settleTimeS-finest.assessment.settleTimeS),
      terminalPositionM:Math.max(...c.run.state.positionWorldM.map((v,i)=>Math.abs(v-finest.run.state.positionWorldM[i]))),
      terminalRateRadS:Math.max(...c.run.state.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-finest.run.state.angularVelocityBodyRadS[i]))),
      pathSettleTimeS:c.pathAssessment.settleTimeS===null||finest.pathAssessment.settleTimeS===null?Infinity:Math.abs(c.pathAssessment.settleTimeS-finest.pathAssessment.settleTimeS),
      classificationAgrees:c.assessment.accepted===finest.assessment.accepted&&c.pathAssessment.accepted===finest.pathAssessment.accepted};
    return {...d,passes:d.classificationAgrees&&Object.entries(refinementGates).every(([key,gate])=>d[key]<=gate)};
  });
});
// Verification can pass while a controller recovery acceptance test fails.
// This report must preserve that distinction rather than changing the gates.
const verificationPassed=reference.ok&&verifyTrimTrace(reference).valid&&cases.every(c=>c.compensation.valid&&c.prefixUnchanged&&c.run.ok&&c.assessment.completed&&c.assessment.excited&&c.assessment.controlsValid)&&refinements.every(r=>r.reference.ok&&verifyTrimTrace(r.reference).valid&&r.runs.every(c=>c.run.ok&&c.compensation.valid))&&differences.every(d=>d.passes);
const paths=[...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json',
  'scripts/verify-disturbance-recovery.mjs','tests/climb-disturbance.test.mjs','tests/disturbance-recovery.test.mjs','tests/lateral-allocation.test.mjs','tests/path-guidance.test.mjs','tests/fixtures/lateral-allocation-cases.json','tests/fixtures/calm-before-crosswind-hashes.json'];
paths.push('scripts/verify-trim-trace.mjs','tests/wind-compensation.test.mjs');
const report={schemaVersion:3,verificationPassed,previousControllerEvidence:'flight-wind-compensation-verification.json',allRecoveryCasesAccepted:cases.every(c=>c.assessment.accepted),allPathCasesAccepted:cases.every(c=>c.pathAssessment.accepted),gates:RECOVERY_GATES,pathGates:PATH_RECOVERY_GATES,refinementGates,selectedRefinementCases:selected,reference,cases,refinements,differences,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  limitations:['Artificial external torque pulses; not a wind-gust or sensor-error model.','Fixed original empty trainer and calm sea-level conditions.','Relative attitude recovery and absolute centreline recovery are separate gates.','Bounded path feedback added; original inner controller gains and recovery limits preserved.']};
writeFileSync(new URL('docs/flight-disturbance-verification.json',root),JSON.stringify(report)+'\n');
console.log(JSON.stringify({verificationPassed,allRecoveryCasesAccepted:report.allRecoveryCasesAccepted,allPathCasesAccepted:report.allPathCasesAccepted,differences},null,2));
if(!verificationPassed)process.exitCode=1;
