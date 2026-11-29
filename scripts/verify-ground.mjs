import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {trainer,state,environment,controls} from '../tests/helpers/ground-cases.mjs';
import {createTrainerGround,stepTrainerGround} from '../simulation/runtime/trainer-ground.js';
import {wheelContactLoads,stepWithWheelContacts} from '../simulation/runtime/wheel-contact.js';
import {lowSpeedAirLoads} from '../simulation/runtime/low-speed-air.js';
import {invariants} from '../simulation/runtime/rigid-body.js';
const root=new URL('../',import.meta.url),model=createTrainerGround(trainer),weight=2.2*9.80665;
const read=p=>JSON.parse(readFileSync(new URL(p,root)));
const reference=read('tests/fixtures/low-speed-model-comparison-v1.json');
for(const [path,expected] of Object.entries(reference.sourceSha256)){
  if(createHash('sha256').update(readFileSync(new URL(path,root))).digest('hex')!==expected)throw new Error(`Stale reference: ${path}`);
}
const aeroComparisons=reference.points.map(p=>{
  const a=p.alphaDeg*Math.PI/180,s=state({velocityWorldMs:[p.speedMs*Math.cos(a),0,p.speedMs*Math.sin(a)]});
  const result=lowSpeedAirLoads(model.air,s,environment,controls);
  return {...p,regime:result.regime,approximationForceBodyN:result.forceBodyN,approximationMomentBodyNm:result.momentBodyNm,
    forceDifferenceN:result.forceBodyN.map((x,i)=>x-p.forceBodyN[i]),momentDifferenceNm:result.momentBodyNm.map((x,i)=>x-p.momentBodyNm[i])};
});
const gravity=()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,weight],momentBodyNm:[0,0,0]});
const energy=(s,c)=>{const i=invariants(model.body,s);return i.translationalEnergyJ+i.rotationalEnergyJ-weight*s.positionWorldM[2]+c.springEnergyJ;};
let s=state({positionWorldM:[0,0,-.19]}),e0=energy(s,wheelContactLoads(model.gear,s)),maxE=e0,events=[];
for(let i=0;i<200;i++){const r=stepWithWheelContacts(model.body,model.gear,s,.01,gravity);s=r.state;events.push(...r.events);maxE=Math.max(maxE,energy(s,r.contact));}
const settling={durationS:2,finalState:s,weightBalanceErrorN:Math.abs(wheelContactLoads(model.gear,s).forceWorldN[2]+weight),
  maxEnergyIncreaseJ:maxE-e0,maxEnergyIncreaseFraction:(maxE-e0)/e0,firstContact:events.find(e=>e.type==='contact')};
function drop(h){let stateNow=state({positionWorldM:[0,0,-.19],velocityWorldMs:[.3,0,0]}),events=[];let result;
  for(let i=0;i<25;i++){result=stepWithWheelContacts(model.body,model.gear,stateNow,.01,gravity,{maxSubstepS:h});stateNow=result.state;events.push(...result.events);}
  return {requestedMaxSubstepS:h,actualSubstepS:result.substepS,state:stateNow,firstContact:events.find(e=>e.type==='contact')};}
const refinement=[.0005,.00025,.000125].map(drop),fine=refinement.at(-1);
for(const r of refinement){r.maxPositionDifferenceM=Math.max(...r.state.positionWorldM.map((v,i)=>Math.abs(v-fine.state.positionWorldM[i])));
  r.maxVelocityDifferenceMs=Math.max(...r.state.velocityWorldMs.map((v,i)=>Math.abs(v-fine.state.velocityWorldMs[i])));}
function crosswind(sign){let s=state({positionWorldM:[0,0,-.18+weight/6000]});for(let i=0;i<40;i++)s=stepTrainerGround(model,s,.01,{...environment,windWorldMs:[0,sign*3,0]},controls).state;return s;}
const positiveWind=crosswind(1),negativeWind=crosswind(-1);
const mirrorErrors={positionM:Math.max(...positiveWind.positionWorldM.map((v,i)=>Math.abs(v-negativeWind.positionWorldM[i]*(i===1?-1:1)))),
  angularRateRadS:Math.max(...positiveWind.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-negativeWind.angularVelocityBodyRadS[i]*(i===1?1:-1))))};
const gates={settledVerticalSpeedMs:1e-4,weightBalanceErrorN:.02,energyIncreaseFraction:.002,positionRefinementM:1e-4,velocityRefinementMs:1e-3,mirrorError:1e-8,firstContactTimeErrorS:.001};
const passes=Math.abs(s.velocityWorldMs[2])<gates.settledVerticalSpeedMs&&settling.weightBalanceErrorN<gates.weightBalanceErrorN&&settling.maxEnergyIncreaseFraction<=gates.energyIncreaseFraction&&
  refinement.every(r=>r.maxPositionDifferenceM<gates.positionRefinementM&&r.maxVelocityDifferenceMs<gates.velocityRefinementMs&&Math.abs(r.firstContact.timeBracketS[0]-Math.sqrt(.02/9.80665))<gates.firstContactTimeErrorS)&&
  mirrorErrors.positionM<gates.mirrorError&&mirrorErrors.angularRateRadS<gates.mirrorError;
const paths=['simulation/runtime/ground-math.js','simulation/runtime/low-speed-air.js','simulation/runtime/wheel-contact.js','simulation/runtime/trainer-ground.js',
  'simulation/reference_low_speed.py','tests/fixtures/low-speed-model-comparison-v1.json','tests/low-speed-air.test.mjs','tests/wheel-contact.test.mjs','tests/trainer-ground.test.mjs','scripts/verify-ground.mjs'];
const report={schemaVersion:1,stage:'1D airflow/contact slice only',model:model.version,passes,gates,settling,refinement,crosswind:{positiveWind,negativeWind,mirrorErrors},
  lowSpeedComparison:{scope:reference.scope,accuracyGate:null,points:aeroComparisons},
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  limitations:['Low-speed coefficients, gear geometry and compliance are assumed, not measured.','Passing numerical checks does not validate takeoff, ground handling limits or aircraft safety.','Static friction, tyre spin, steering/braking, propwash, actuator dynamics and controlled takeoff remain absent.']};
writeFileSync(new URL('docs/flight-ground-verification.json',root),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({passes,settling:{verticalSpeedMs:s.velocityWorldMs[2],weightBalanceErrorN:settling.weightBalanceErrorN,maxEnergyIncreaseJ:settling.maxEnergyIncreaseJ},
  refinement:refinement.map(r=>({requested:r.requestedMaxSubstepS,actual:r.actualSubstepS,positionErrorM:r.maxPositionDifferenceM,velocityErrorMs:r.maxVelocityDifferenceMs})),mirrorErrors,
  comparisonMaxForceDifferenceN:Math.max(...aeroComparisons.flatMap(p=>p.forceDifferenceN.map(Math.abs))),comparisonMaxMomentDifferenceNm:Math.max(...aeroComparisons.flatMap(p=>p.momentDifferenceNm.map(Math.abs)))},null,2));
if(!passes)process.exitCode=1;
