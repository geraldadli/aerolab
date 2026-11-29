import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {createFlightSite,assessFlightSite} from '../simulation/runtime/flight-site.js';
const root=new URL('../',import.meta.url),read=p=>readFileSync(new URL(p,root)),source=JSON.parse(read('docs/flight-climb-verification.json'));
if(!source.passes||!source.runs.every(r=>r.ok))throw new Error('Passing climb verification required first.');
const obstacle=(x,h=15)=>({id:'departure-obstacle',minWorldM:[x,-4,-h],maxWorldM:[x+2,4,0]});
const scenarios=[
  {id:'default-site',settings:{},expected:'passed'},
  {id:'near-obstacle',settings:{obstacles:[obstacle(150)]},expected:'blocked'},
  {id:'tall-obstacle',settings:{obstacles:[obstacle(165,18)]},expected:'blocked'},
  {id:'narrow-corridor',settings:{runway:{startM:-2,endM:160,halfWidthM:.8}},expected:'blocked'},
  {id:'short-runway',settings:{runway:{startM:-2,endM:5,halfWidthM:3}},expected:'blocked'},
  {id:'unreached-obstacle',settings:{obstacles:[obstacle(180)]},expected:'incomplete'},
];
const runs=source.runs.map(r=>({airStepS:r.integration.airStepS,assessment:assessFlightSite(r.envelope,createFlightSite(),r.trace,{sourceRunOk:r.ok})}));
const cases=scenarios.map(c=>({...c,assessment:assessFlightSite(source.runs[0].envelope,createFlightSite(c.settings),source.runs[0].trace,{sourceRunOk:true})}));
const reference=runs.at(-1).assessment,gates={passageTimeS:.02};
const differences=runs.slice(0,-1).map(r=>({airStepS:r.airStepS,passageTimeS:Math.abs(r.assessment.passages[0].timeBracketS[1]-reference.passages[0].timeBracketS[1])}));
const paths=['simulation/runtime/flight-site.js','tests/flight-site.test.mjs','simulation/preview/climb-view.js','simulation/preview/index.html','simulation/preview/site-worker.js','simulation/preview/site-presenter.js','tests/site-presenter.test.mjs','scripts/verify-flight-site.mjs','docs/flight-climb-verification.json','simulation/preview/climb-replay.json'];
const passes=runs.every(r=>r.assessment.ok)&&cases.every(c=>c.assessment.status===c.expected)&&differences.every(d=>d.passageTimeS<=gates.passageTimeS);
const report={schemaVersion:1,passes,stage:'Finite obstacles and full-envelope runway corridor assessment',gates,differences,runs,cases,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(read(p)).digest('hex')])),
  limitations:['Geometry assessment of a recorded calm-air flight; does not replan or calculate collision response.','Piecewise linear translation and shortest-arc rotation between source samples; not a guarantee about unresolved dynamics between them.','Conservative body boxes and outer propeller prism may reject a near miss. Unresolved sweeps are blocked.','Runway-aligned lateral corridor is an explicit restrictive planning rule, not a general runway certification standard.']};
writeFileSync(new URL('docs/flight-site-verification.json',root),JSON.stringify(report)+'\n');
console.log(JSON.stringify({passes,differences,cases:cases.map(c=>({id:c.id,status:c.assessment.status,failure:c.assessment.failure,passages:c.assessment.passages}))},null,2));
if(!passes)process.exitCode=1;
