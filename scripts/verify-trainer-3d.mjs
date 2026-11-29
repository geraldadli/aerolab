import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {createTrainer3D,lookupTrainerCoefficients,TRAINER_3D_VERSION} from '../simulation/runtime/trainer-3d.js';
const root=new URL('../',import.meta.url),read=p=>JSON.parse(readFileSync(new URL(p,root)));
const data=read('simulation/data/trainer-3d-v1.json'),references=read('tests/fixtures/trainer-3d-reference-v1.json'),trainer=createTrainer3D(data);
const holdout=read('tests/fixtures/trainer-3d-holdout-v1.json');
const points=[...references.points,...holdout.points];
const worst=data.fields.map(()=>({absoluteError:0}));let failures=0;
for(const point of points){
  const actual=lookupTrainerCoefficients(trainer,point.input);let failed=false;
  actual.forEach((value,i)=>{
    const error=Math.abs(value-point.coefficients[i]);
    if(error>worst[i].absoluteError)worst[i]={absoluteError:error,caseId:point.id,input:point.input};
    if(error>references.gates[data.fields[i]])failed=true;
  });
  if(failed)failures++;
}
const report={schemaVersion:1,stage:'1C',adapter:TRAINER_3D_VERSION,modelId:data.id,limits:data.limits,
  directReferencePoints:points.length,developmentChecks:references.points.length+holdout.recheckedPoints,freshHoldoutChecks:holdout.freshPoints,failedPoints:failures,passes:failures===0,
  worstByField:Object.fromEntries(data.fields.map((key,i)=>[key,{...worst[i],limit:references.gates[key]}])),
  provenance:data.provenance,
  sourceSha256:Object.fromEntries(['simulation/runtime/trainer-3d.js','simulation/data/trainer-3d-v1.json','tests/fixtures/trainer-3d-reference-v1.json',
    'tests/fixtures/trainer-3d-holdout-v1.json','simulation/reference_trainer_3d_holdout.py','tests/trainer-3d.test.mjs']
    .map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  scope:'Numerical surrogate comparison with direct AeroSandbox, not measured aircraft validation. Full test suite covers mass, signs, scaling, motion and regression.'};
writeFileSync(new URL('docs/flight-trainer-3d-verification.json',root),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({passes:report.passes,points:report.directReferencePoints,failures,maxErrors:worst.map(w=>w.absoluteError)},null,2));
if(failures)process.exitCode=1;
