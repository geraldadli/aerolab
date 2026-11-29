import {readFileSync,writeFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {RECOVERY_GATES} from '../simulation/runtime/disturbance-recovery.js';
import {PATH_RECOVERY_GATES} from '../simulation/runtime/path-recovery.js';
const root=new URL('../',import.meta.url),read=p=>JSON.parse(readFileSync(new URL(p,root)));
const old=read('docs/flight-before-wind-compensation.json'),calm=read('tests/fixtures/calm-before-crosswind-hashes.json');
const model=createCalmClimb(calibrated,{steadyWindCompensation:false}),results=[];
const hash=r=>createHash('sha256').update(JSON.stringify(r.trace.map(({state,actuators,energyWh})=>({state,actuators,energyWh})))).digest('hex');
function check(id,options,expected){const r=runCalmClimb(model,options),actual=hash(r);results.push({id,ok:r.ok,historySha256:actual,matches:actual===expected});console.log(`${id}: exact history=${actual===expected}`);}
check('default',{},old.defaultHistorySha256);check('reference',{observationEndS:15},calm.reference);
for(const axis of ['roll','pitch','yaw'])for(const sign of [-1,1]){const id=`${axis}-${sign>0?'positive':'negative'}`;check(id,{observationEndS:15,disturbance:{axis,sign}},calm.cases[id]);}
for(const c of old.crosswind.cases)check(c.id,{observationEndS:15,climbCrosswindMs:c.climbCrosswindMs},c.historySha256);
const gatesUnchanged=old.calm.cases.every(c=>JSON.stringify(c.assessment.gates)===JSON.stringify(RECOVERY_GATES)&&JSON.stringify(c.pathAssessment.gates)===JSON.stringify(PATH_RECOVERY_GATES))&&old.crosswind.cases.every(c=>JSON.stringify(c.assessment.gates)===JSON.stringify(PATH_RECOVERY_GATES));
const paths=[...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),'scripts/verify-wind-compensation.mjs','docs/flight-before-wind-compensation.json','tests/fixtures/calm-before-crosswind-hashes.json','tests/wind-compensation.test.mjs'];
const report={passes:gatesUnchanged&&results.every(r=>r.ok&&r.matches),gatesUnchanged,previousControllerVersion:model.version,results,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')]))};
writeFileSync(new URL('docs/flight-wind-compensation-verification.json',root),JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({passes:report.passes,gatesUnchanged}));if(!report.passes)process.exitCode=1;
