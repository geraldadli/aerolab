import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
const root=new URL('../',import.meta.url),r=JSON.parse(readFileSync(new URL('docs/flight-crosswind-verification.json',root)));
for(const [p,h] of Object.entries(r.sourceSha256))if(createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')!==h)throw new Error(`Stale crosswind evidence: ${p}`);
const failed=r.cases.filter(c=>!c.assessment.accepted).map(c=>({windMs:c.climbCrosswindMs,reasons:c.assessment.reasons}));
console.log(JSON.stringify({verificationPassed:r.verificationPassed,allCrosswindCasesAccepted:r.allCrosswindCasesAccepted,failed},null,2));
process.exitCode=!r.verificationPassed?1:r.allCrosswindCasesAccepted&&failed.length===0?0:2;
