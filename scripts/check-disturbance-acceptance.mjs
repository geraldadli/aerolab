import {readFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
const root=new URL('../',import.meta.url),report=JSON.parse(readFileSync(new URL('docs/flight-disturbance-verification.json',root)));
for(const [path,hash] of Object.entries(report.sourceSha256)){
  if(createHash('sha256').update(readFileSync(new URL(path,root))).digest('hex')!==hash)throw new Error(`Stale disturbance evidence: ${path}`);
}
const failed=report.cases.filter(c=>!c.assessment.accepted).map(c=>({case:c.id,reasons:c.assessment.reasons}));
const pathFailed=report.cases.filter(c=>!c.pathAssessment?.accepted).map(c=>c.id);
console.log(JSON.stringify({verificationPassed:report.verificationPassed,allRecoveryCasesAccepted:report.allRecoveryCasesAccepted,allPathCasesAccepted:report.allPathCasesAccepted,failed,pathFailed},null,2));
process.exitCode=!report.verificationPassed?1:report.allRecoveryCasesAccepted&&report.allPathCasesAccepted&&failed.length===0&&pathFailed.length===0?0:2;
