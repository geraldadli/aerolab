import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {data,calibrated,accelerationProbe} from '../tests/helpers/calibration-cases.mjs';
import {trainer,air,environment,controls,state} from '../tests/helpers/ground-cases.mjs';
import {calibratedAirLoads,lookupLowReCoefficients} from '../simulation/runtime/calibrated-air.js';
import {lowSpeedAirLoads} from '../simulation/runtime/low-speed-air.js';
import {createCalibratedGear,parkedTrainerState} from '../simulation/runtime/calibrated-gear.js';
import {wheelContactLoads,stepWithWheelContacts} from '../simulation/runtime/wheel-contact.js';
import {invariants} from '../simulation/runtime/rigid-body.js';
const root=new URL('../',import.meta.url),read=p=>JSON.parse(readFileSync(new URL(p,root))),hash=p=>createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex');
for(const [p,h] of Object.entries(data.provenance.sourceSha256))if(hash(p)!==h)throw new Error(`Stale low-Re data: ${p}`);
const refs=['reference','holdout'].map(name=>read(`tests/fixtures/trainer-low-re-${name}-v1.json`));
const worst=data.fields.map(()=>({absoluteError:0}));let failedPoints=0;
for(const ref of refs){
  if(JSON.stringify(ref.sourceSha256)!==JSON.stringify(data.provenance.sourceSha256))throw new Error('Stale comparison fixture.');
  for(const p of ref.points){let failed=false;lookupLowReCoefficients(calibrated.air,p.input).forEach((v,i)=>{
    const e=Math.abs(v-p.coefficients[i]);if(e>worst[i].absoluteError)worst[i]={absoluteError:e,case:p.id,input:p.input};if(e>data.verificationGates[data.fields[i]])failed=true;
  });if(failed)failedPoints++;}
}
const ledger=read('tests/fixtures/low-speed-model-comparison-v1.json');
for(const [p,h] of Object.entries(ledger.sourceSha256))if(hash(p)!==h)throw new Error(`Stale original ledger: ${p}`);
const comparisons=ledger.points.map(p=>{
  const alpha=p.alphaDeg*Math.PI/180,s=state({velocityWorldMs:[p.speedMs*Math.cos(alpha),0,p.speedMs*Math.sin(alpha)]});
  const before=lowSpeedAirLoads(air,s,environment,controls),after=calibratedAirLoads(calibrated.air,s,environment,controls);
  const errors=result=>({forceN:result.forceBodyN.map((v,i)=>v-p.forceBodyN[i]),momentNm:result.momentBodyNm.map((v,i)=>v-p.momentBodyNm[i])});
  return {...p,before:errors(before),after:errors(after),regime:after.regime,calibrationWeight:after.calibrationWeight};
});
const maxima=which=>({forceN:Math.max(...comparisons.flatMap(p=>p[which].forceN.map(Math.abs))),momentNm:Math.max(...comparisons.flatMap(p=>p[which].momentNm.map(Math.abs)))});
const weight=2.2*9.80665,gravity=()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,weight],momentBodyNm:[0,0,0]});
const variants=[{},...['staticSagM','heaveDampingRatio','rollingCoefficient','lateralCoefficient'].flatMap((k,i)=>[[.003,.006],[.45,.85],[.02,.05],[.4,.8]][i].map(value=>({[k]:value})))];
function gearCase(options,h=.0005){
  const p=createCalibratedGear(trainer,options);let s=state({positionWorldM:[0,0,-.19]}),maxCompressionM=0,peakNormalN=0,energy0=-weight*s.positionWorldM[2],maxEnergy=energy0,dropTransientState;
  for(let i=0;i<200;i++){
    const r=stepWithWheelContacts(trainer.body,p.gear,s,.01,gravity,{maxSubstepS:h});s=r.state;
    const iv=invariants(trainer.body,s),e=iv.translationalEnergyJ+iv.rotationalEnergyJ-weight*s.positionWorldM[2]+r.contact.springEnergyJ;maxEnergy=Math.max(maxEnergy,e);
    maxCompressionM=Math.max(maxCompressionM,...r.contact.contacts.map(c=>c.compressionM));peakNormalN=Math.max(peakNormalN,...r.contact.contacts.map(c=>c.normalN));
    if(i===24)dropTransientState=s;
  }
  const settled=wheelContactLoads(p.gear,s),droppedState=s;
  s=state({...parkedTrainerState(p),velocityWorldMs:[3,0,0]});
  for(let i=0;i<100;i++)s=stepWithWheelContacts(trainer.body,p.gear,s,.01,gravity,{maxSubstepS:h}).state;
  const lateral=wheelContactLoads(p.gear,state({...parkedTrainerState(p),velocityWorldMs:[0,.1,0]}));
  return {targets:p.targets,wheelParameters:p.gear.wheels,sampleIntervalS:.01,peakNormalN,maxCompressionM,dropTransientState,settledVerticalSpeedMs:droppedState.velocityWorldMs[2],
    weightBalanceErrorN:Math.abs(settled.forceWorldN[2]+weight),maxEnergyIncreaseFraction:(maxEnergy-energy0)/energy0,
    dropFinalState:droppedState,rollFinalState:s,lateralForceAtPointOneMsN:lateral.forceWorldN[1],evidence:p.evidence};
}
const gearSensitivity=variants.map(v=>gearCase(v));
const fineGear=gearCase({},.00025),finestGear=gearCase({},.000125);
const differences=(a,b)=>({positionM:Math.max(...a.positionWorldM.map((v,i)=>Math.abs(v-b.positionWorldM[i]))),velocityMs:Math.max(...a.velocityWorldMs.map((v,i)=>Math.abs(v-b.velocityWorldMs[i])))});
const gearRefinement=[differences(gearSensitivity[0].dropTransientState,finestGear.dropTransientState),differences(fineGear.dropTransientState,finestGear.dropTransientState)];
const acceleration=accelerationProbe(),accelerationFine=accelerationProbe(.00025),accelerationDifference=differences(acceleration.state,accelerationFine.state);
const before=maxima('before'),after=maxima('after');
const gates={ledgerForceN:.10,ledgerMomentNm:.02,settledVerticalSpeedMs:1e-4,weightBalanceErrorN:.02,energyIncreaseFraction:.002,positionRefinementM:1e-4,velocityRefinementMs:1e-3};
const passes=failedPoints===0&&after.forceN<gates.ledgerForceN&&after.momentNm<gates.ledgerMomentNm&&
  gearSensitivity.every(r=>Math.abs(r.settledVerticalSpeedMs)<gates.settledVerticalSpeedMs&&r.weightBalanceErrorN<gates.weightBalanceErrorN&&r.maxEnergyIncreaseFraction<=gates.energyIncreaseFraction)&&
  gearRefinement.every(r=>r.positionM<gates.positionRefinementM&&r.velocityMs<gates.velocityRefinementMs)&&
  acceleration.state.velocityWorldMs[0]>=8.5&&accelerationFine.state.velocityWorldMs[0]>=8.5&&acceleration.minimumWheelLoadN>0&&accelerationFine.minimumWheelLoadN>0&&
  accelerationDifference.positionM<gates.positionRefinementM&&accelerationDifference.velocityMs<gates.velocityRefinementMs;
const paths=['simulation/generate_low_re.py','simulation/runtime/calibrated-air.js','simulation/runtime/calibrated-gear.js','simulation/runtime/calibrated-ground.js',
  'simulation/data/trainer-low-re-v1.json','tests/fixtures/trainer-low-re-reference-v1.json','tests/fixtures/trainer-low-re-holdout-v1.json','tests/calibration.test.mjs','tests/helpers/calibration-cases.mjs','scripts/verify-calibration.mjs'];
const report={schemaVersion:1,stage:'1D model-to-model airflow calibration and virtual gear tuning',model:calibrated.version,passes,gates,
  lowRe:{points:refs.reduce((s,r)=>s+r.points.length,0),freshPoints:refs[1].points.length,failedPoints,worstByField:Object.fromEntries(data.fields.map((f,i)=>[f,{...worst[i],gate:data.verificationGates[f]}])),provenance:data.provenance},
  originalLedger:{before,after,comparisons},gearSensitivity,gearRefinement,acceleration:{coarse:acceleration,fine:accelerationFine,difference:accelerationDifference},
  sourceSha256:Object.fromEntries(paths.map(p=>[p,hash(p)])),
  limitations:['Agreement with AeroSandbox is not measured validation.','Gear sag/damping targets and friction sensitivity ranges are assumed, not measured.','Partial/fallback low-flow states retain explicit calibration weight and reason.','Acceleration uses a synthetic CG force; propulsion, actuators and a takeoff controller are not implemented.']};
writeFileSync(new URL('docs/flight-calibration-verification.json',root),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({passes,directPoints:report.lowRe.points,failedPoints,before,after,gearCases:gearSensitivity.length,
  gearRefinement,acceleration:{timeS:acceleration.state.timeS,speedMs:acceleration.state.velocityWorldMs[0],distanceM:acceleration.state.positionWorldM[0],minimumWheelLoadN:acceleration.minimumWheelLoadN,peakPitchRateRadS:acceleration.peakPitchRateRadS,difference:accelerationDifference}},null,2));
if(!passes)process.exitCode=1;
