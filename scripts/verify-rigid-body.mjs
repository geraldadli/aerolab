// Quantitative supplementary report. npm test is the full acceptance suite.
import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {RIGID_BODY_VERSION} from '../simulation/runtime/rigid-body.js';
import {referenceErrors,convergence,conservation} from '../tests/helpers/rigid-body-cases.mjs';
const root=new URL('../',import.meta.url);
const hash=path=>createHash('sha256').update(readFileSync(new URL(path,root))).digest('hex');
const reference=JSON.parse(readFileSync(new URL('tests/fixtures/rigid-body-reference-v1.json',root)));
const limits={positionM:1e-6,velocityMs:1e-6,angularVelocityRadS:1e-7,orientationVector:1e-7};
const cases=reference.cases.map(c=>{
  const maxErrors=referenceErrors(c);
  return {id:c.id,samples:c.samples.length,dtS:.005,maxErrors,limits,passes:Object.entries(limits).every(([k,limit])=>maxErrors[k]<limit)};
});
const conservationResults=[.04,.02,.01].map(dt=>{
  const r=conservation(dt);return {...r,passes:r.maxRelativeEnergyDrift<1e-5&&r.maxRelativeMomentumDrift<1e-5&&r.maxQuaternionNormError<=1e-10};
});
const refinement=convergence(reference.cases.find(c=>c.id==='smooth-state-dependent'));
refinement.passes=refinement.ratios.every(r=>r>8);
const report={schemaVersion:1,date:'2026-11-16',stage:'1B-free-rigid-body',kernelVersion:RIGID_BODY_VERSION,
  scope:'Synthetic numerical verification only; no trainer 6DOF integration, ground contact, measured validation or NASA test-case execution.',
  referenceProvenance:reference.provenance,cases,conservation:conservationResults,refinement,
  sourceSha256:Object.fromEntries(['simulation/runtime/rigid-body.js','simulation/reference_rigid_body.py',
    'tests/rigid-body.test.mjs','tests/helpers/rigid-body-cases.mjs','tests/fixtures/rigid-body-reference-v1.json',
    'tests/fixtures/legacy-trainer-v1.json','scripts/verify-rigid-body.mjs'].map(p=>[p,hash(p)]))};
report.passes=cases.every(c=>c.passes)&&conservationResults.every(c=>c.passes)&&refinement.passes;
writeFileSync(new URL('docs/flight-motion-verification.json',root),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({passes:report.passes,referenceCases:cases.map(c=>({id:c.id,...c.maxErrors})),
  conservationAtDt001:conservationResults.at(-1),refinementRatios:refinement.ratios},null,2));
if(!report.passes)process.exitCode=1;
