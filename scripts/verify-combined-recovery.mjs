import {readFileSync,writeFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {RECOVERY_GATES} from '../simulation/runtime/disturbance-recovery.js';
import {PATH_RECOVERY_GATES} from '../simulation/runtime/path-recovery.js';
import {COMBINED_CASES,COMBINED_REFINEMENT_GATES,assessCombinedRecovery,compareCombinedRefinement} from './combined-recovery.mjs';
const root=new URL('../',import.meta.url),model=createCalmClimb(calibrated),observationEndS=15;
const hash=bytes=>createHash('sha256').update(bytes).digest('hex');
const historyHash=r=>hash(JSON.stringify(r.trace.map(({state,actuators,energyWh,guidanceIntegrals,windCompensation})=>({state,actuators,energyWh,guidanceIntegrals,windCompensation}))));
function priorReferences(){
  const bytes=readFileSync(new URL('docs/flight-crosswind-verification.json',root)),old=JSON.parse(bytes);
  for(const [p,h] of Object.entries(old.sourceSha256))if(hash(readFileSync(new URL(p,root)))!==h)throw new Error(`Prior crosswind evidence is stale: ${p}`);
  return {reportSha256:hash(bytes),histories:Object.fromEntries(old.cases.filter(c=>Math.abs(c.climbCrosswindMs)===.1).map(c=>[c.climbCrosswindMs,historyHash(c.run)]))};
}
const prior=priorReferences(),references=[],cases=[];
for(const climbCrosswindMs of [-.1,.1]){
  const run=runCalmClimb(model,{observationEndS,climbCrosswindMs});
  references.push({climbCrosswindMs,run,historySha256:historyHash(run),matchesPrior:historyHash(run)===prior.histories[climbCrosswindMs]});
  console.log(`Reference wind ${climbCrosswindMs}: ok=${run.ok}, previous history identical=${references.at(-1).matchesPrior}`);
  for(const spec of COMBINED_CASES.filter(c=>c.climbCrosswindMs===climbCrosswindMs)){
    const disturbed=runCalmClimb(model,{observationEndS,climbCrosswindMs,disturbance:spec.disturbance}),result=assessCombinedRecovery(run,disturbed);
    cases.push({...spec,run:disturbed,result});
    console.log(JSON.stringify({id:spec.id,flightOk:disturbed.ok,accepted:result.accepted,attitudeSettleS:result.assessment.settleTimeS,pathSettleS:result.pathAssessment.settleTimeS,finalY:result.pathAssessment.final?.crossTrackM,reasons:result.reasons}));
  }
}
const selected=new Set();
for(const wind of [-.1,.1]){
  const group=cases.filter(c=>c.climbCrosswindMs===wind),largest=key=>group.reduce((a,b)=>(key(a)??Infinity)>(key(b)??Infinity)?a:b).id;
  selected.add(largest(c=>c.result.assessment.peakAttitudeErrorDeg));
  selected.add(largest(c=>c.result.assessment.settleTimeS));
  selected.add(largest(c=>c.result.pathAssessment.settleTimeS));
  selected.add(group.find(c=>c.disturbance.axis==='roll'&&c.disturbance.sign===1).id);
  const failed=group.find(c=>!c.result.accepted);if(failed)selected.add(failed.id);
}
const selectedRefinementCases=[...selected],refinements=[];
for(const airStepS of [.00125,.000625])for(const climbCrosswindMs of [-.1,.1]){
  const reference=runCalmClimb(model,{observationEndS,airStepS,climbCrosswindMs}),runs=[];
  for(const spec of cases.filter(c=>c.climbCrosswindMs===climbCrosswindMs&&selected.has(c.id))){
    const run=runCalmClimb(model,{observationEndS,airStepS,climbCrosswindMs,disturbance:spec.disturbance}),result=assessCombinedRecovery(reference,run);
    // Full standard trajectories are retained. Refined runs keep diagnostics,
    // error histories, endpoint and a physical/controller history hash.
    const {trace,baseline,...summary}=run;
    runs.push({id:spec.id,climbCrosswindMs,disturbance:spec.disturbance,run:summary,result,historySha256:historyHash(run)});
    console.log(`Refinement ${airStepS}: ${spec.id}, accepted=${result.accepted}, attitude=${result.assessment.settleTimeS}, path=${result.pathAssessment.settleTimeS}`);
  }
  refinements.push({airStepS,climbCrosswindMs,reference:{ok:reference.ok,reason:reference.reason,state:reference.state,integration:reference.integration,historySha256:historyHash(reference)},runs});
}
const differences=selectedRefinementCases.flatMap(id=>{
  const fine=refinements.filter(r=>r.airStepS===.000625).flatMap(r=>r.runs).find(c=>c.id===id);
  const medium=refinements.filter(r=>r.airStepS===.00125).flatMap(r=>r.runs).find(c=>c.id===id);
  return [compareCombinedRefinement(cases.find(c=>c.id===id),fine),compareCombinedRefinement(medium,fine)];
});
const numericallyValid=c=>c.run.ok&&c.result.referenceAccepted&&c.result.prefixUnchanged&&c.result.assessment.completed&&c.result.assessment.excited&&c.result.assessment.controlsValid&&c.result.compensation.valid;
const verificationPassed=cases.length===12&&references.every(r=>r.run.ok&&r.matchesPrior)&&cases.every(numericallyValid)&&refinements.every(r=>r.reference.ok&&r.runs.every(numericallyValid))&&differences.every(d=>d.passes);
const paths=[...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),
 'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json','scripts/combined-recovery.mjs','scripts/verify-combined-recovery.mjs','scripts/check-combined-recovery-acceptance.mjs','scripts/verify-trim-trace.mjs','tests/combined-recovery.test.mjs','docs/flight-combined-recovery-contract.md'];
const report={schemaVersion:1,verificationPassed,allCombinedCasesAccepted:cases.every(c=>c.result.accepted),gates:RECOVERY_GATES,pathGates:PATH_RECOVERY_GATES,refinementGates:COMBINED_REFINEMENT_GATES,selectedRefinementCases,priorReferenceEvidence:prior,references,cases,refinements,differences,
 sourceSha256:Object.fromEntries(paths.map(p=>[p,hash(readFileSync(new URL(p,root)))])),
 limitations:['Fixed empty trainer, ±0.10 m/s crosswind and existing small torque pulses only.','Wind applies to an airborne continuation after calm takeoff setup; no crosswind takeoff or wind-entry model.','Full standard trajectories; refined diagnostics/error histories/endpoints and hashes. Re-run script for full refined trajectories.','No controller/data/limit changes; numerical verification is separate from combined flight acceptance.']};
writeFileSync(new URL('docs/flight-combined-recovery-verification.json',root),JSON.stringify(report)+'\n');
console.log(JSON.stringify({verificationPassed,allCombinedCasesAccepted:report.allCombinedCasesAccepted,selectedRefinementCases,differences},null,2));
if(!verificationPassed)process.exitCode=1;
