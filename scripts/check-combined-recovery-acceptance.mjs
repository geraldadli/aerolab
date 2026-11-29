import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {COMBINED_CASES} from './combined-recovery.mjs';
const root=new URL('../',import.meta.url),r=JSON.parse(readFileSync(new URL('docs/flight-combined-recovery-verification.json',root)));
for(const [p,h] of Object.entries(r.sourceSha256))if(createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')!==h)throw new Error(`Stale combined-recovery evidence: ${p}`);
const complete=r.cases.length===12&&COMBINED_CASES.every(spec=>r.cases.filter(c=>c.id===spec.id&&c.climbCrosswindMs===spec.climbCrosswindMs&&c.disturbance.axis===spec.disturbance.axis&&c.disturbance.sign===spec.disturbance.sign).length===1);
const failed=r.cases.filter(c=>!c.result.accepted).map(c=>({id:c.id,reasons:c.result.reasons}));
console.log(JSON.stringify({verificationPassed:r.verificationPassed,completeMatrix:complete,allCombinedCasesAccepted:r.allCombinedCasesAccepted,failed},null,2));
process.exitCode=!r.verificationPassed||!complete?1:r.allCombinedCasesAccepted&&failed.length===0?0:2;
