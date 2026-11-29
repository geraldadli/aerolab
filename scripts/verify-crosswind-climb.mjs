import {readFileSync,writeFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {assessCrosswindClimb} from '../simulation/runtime/crosswind-assessment.js';
import {verifyTrimTrace} from './verify-trim-trace.mjs';
const root=new URL('../',import.meta.url),model=createCalmClimb(calibrated),cases=[];
for(const climbCrosswindMs of [-.1,.1,-.25,.25,-.5,.5]){
  const run=runCalmClimb(model,{observationEndS:15,climbCrosswindMs}),assessment=assessCrosswindClimb(run);
  cases.push({id:`wind-${climbCrosswindMs}`,climbCrosswindMs,run,assessment,compensation:verifyTrimTrace(run)});
  console.log(JSON.stringify({wind:climbCrosswindMs,flightOk:run.ok,accepted:assessment.accepted,final:assessment.final,settle:assessment.settleTimeS,site:assessment.site.status,reason:run.reason}));
}
const accepted=cases.find(c=>c.assessment.accepted);
const selected=[...new Set([-.5,.5,...(accepted?[accepted.climbCrosswindMs]:[])])],refinements=[];
for(const airStepS of [.00125,.000625])for(const climbCrosswindMs of selected){
  const run=runCalmClimb(model,{observationEndS:15,climbCrosswindMs,airStepS}),assessment=assessCrosswindClimb(run);
  refinements.push({climbCrosswindMs,run,assessment,compensation:verifyTrimTrace(run)});console.log(`Refinement ${airStepS}, wind ${climbCrosswindMs}: flight=${run.ok}, accepted=${assessment.accepted}`);
}
const gates={terminalPositionM:.02,terminalRateRadS:.002,settleTimeS:.02};
const differences=selected.flatMap(w=>{
  const fine=refinements.find(c=>c.climbCrosswindMs===w&&c.run.integration.airStepS===.000625);
  return [cases.find(c=>c.climbCrosswindMs===w),refinements.find(c=>c.climbCrosswindMs===w&&c.run.integration.airStepS===.00125)].map(c=>{
    const d={wind:w,airStepS:c.run.integration.airStepS,terminalPositionM:Math.max(...c.run.state.positionWorldM.map((v,i)=>Math.abs(v-fine.run.state.positionWorldM[i]))),
      terminalRateRadS:Math.max(...c.run.state.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-fine.run.state.angularVelocityBodyRadS[i]))),
      settleTimeS:c.assessment.settleTimeS===null||fine.assessment.settleTimeS===null?(c.assessment.settleTimeS===fine.assessment.settleTimeS?0:Infinity):Math.abs(c.assessment.settleTimeS-fine.assessment.settleTimeS),
      classificationAgrees:c.assessment.accepted===fine.assessment.accepted&&c.run.ok===fine.run.ok};
    return {...d,passes:d.classificationAgrees&&Object.entries(gates).every(([k,g])=>d[k]<=g)};
  });
});
const verificationPassed=cases.every(c=>c.compensation.valid&&c.run.ok&&c.assessment.completed&&c.assessment.controlsValid&&c.assessment.saturationSamples===0&&c.assessment.site.ok)&&refinements.every(c=>c.compensation.valid&&c.run.ok&&c.assessment.completed)&&differences.every(d=>d.passes);
const paths=[...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json','scripts/verify-crosswind-climb.mjs','tests/climb-crosswind.test.mjs','docs/flight-crosswind-contract.md'];
paths.push('scripts/verify-trim-trace.mjs','tests/wind-compensation.test.mjs','docs/flight-wind-compensation-contract.md');
const report={schemaVersion:2,verificationPassed,allCrosswindCasesAccepted:cases.every(c=>c.assessment.accepted),selectedRefinementWindsMs:selected,refinementGates:gates,cases,refinements,differences,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  limitations:['Airborne initialization in a fixed wind after calm setup; no crosswind ground takeoff or modeled wind-entry transition.','Bounded lateral trim and matched path feedback; recovery and physical limits unchanged.','No simultaneous torque pulses, gusts, measured airframe data or sensor errors.']};
writeFileSync(new URL('docs/flight-crosswind-verification.json',root),JSON.stringify(report)+'\n');
console.log(JSON.stringify({verificationPassed,allCrosswindCasesAccepted:report.allCrosswindCasesAccepted,differences},null,2));
if(!verificationPassed)process.exitCode=1;
