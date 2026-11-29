// Refresh the documentation benchmark without changing any app or cloud state.
import {readFileSync,writeFileSync,mkdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {DEFAULTS} from '../dist/flight-physics.js';
import {designData,evaluateDesign,optimizeTrainer,testConditions} from '../dist/flight-designs.js';
const root=new URL('../',import.meta.url);
const read=path=>JSON.parse(readFileSync(new URL(path,root),'utf8'));
const catalog=read('dist/aircraft-data/trainer-designs-v1.json');
const optimization=optimizeTrainer(catalog,DEFAULTS);
const summarize=id=>{
  const data=designData(catalog,id),run=evaluateDesign(data,DEFAULTS);
  return {id,model:data.model,conditions:run.conditions,
    takeoff:{...run.takeoff,trace:undefined},balanced:run.balanced,assessment:run.assessment};
};
const files=['dist/flight-physics.js','dist/flight-designs.js','dist/flight-design-worker.js',
  'dist/flight-3d.js','dist/flight.js','dist/flight-design-lab.html','dist/flight.css',
  'dist/aircraft-data/trainer-designs-v1.json','simulation/generate_designs.py'];
const snapshot={generatedAt:new Date().toISOString(),caseId:catalog.caseId,
  provenance:catalog.provenance,conditions:DEFAULTS,optimization,
  original:summarize('original'),optimized:summarize(optimization.selectedId),
  scenarios:testConditions(catalog,optimization.selectedId,DEFAULTS),
  sourceSha256:Object.fromEntries(files.map(file=>[file,createHash('sha256').update(readFileSync(new URL(file,root))).digest('hex')]))};
mkdirSync(new URL('docs/',root),{recursive:true});
writeFileSync(new URL('docs/aircraft-flight-benchmark.json',root),JSON.stringify(snapshot,null,2)+'\n');
console.log(JSON.stringify({selectedId:optimization.selectedId,original:snapshot.original.takeoff.distanceM,
  optimized:snapshot.optimized.takeoff.distanceM,originalEnergy:snapshot.original.takeoff.energyWh,
  optimizedEnergy:snapshot.optimized.takeoff.energyWh,scenarios:snapshot.scenarios.map(r=>({
    name:r.name,original:r.original.distanceM,optimized:r.optimized.distanceM,
    originalState:r.original.assessment.state,optimizedState:r.optimized.assessment.state}))},null,2));
