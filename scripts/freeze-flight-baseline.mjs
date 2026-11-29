// One-time capture. Never overwrite this reference to make a regression pass.
import {readFileSync, writeFileSync, readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {DEFAULTS} from '../dist/flight-physics.js';
import {designData,evaluateDesign,optimizeTrainer,TEST_CONDITIONS} from '../dist/flight-designs.js';
const root=new URL('../',import.meta.url);
const catalog=JSON.parse(readFileSync(new URL('dist/aircraft-data/trainer-designs-v1.json',root)));
const benchmark=JSON.parse(readFileSync(new URL('docs/aircraft-flight-benchmark.json',root)));
const optimization=optimizeTrainer(catalog,DEFAULTS);
if(optimization.selectedId!==benchmark.optimization.selectedId)throw new Error('Existing benchmark winner changed. Investigate before freezing.');
const scenarios=TEST_CONDITIONS.map(s=>{
  const conditions={...DEFAULTS,...s.patch};
  return {id:s.id,conditions,runs:['original',optimization.selectedId].map(id=>evaluateDesign(designData(catalog,id),conditions))};
});
for(const [i,key] of ['original','optimized'].entries()){
  if(Math.abs(scenarios[0].runs[i].takeoff.distanceM-benchmark[key].takeoff.distanceM)>1e-9)
    throw new Error('Existing numerical benchmark changed. Investigate before freezing.');
}
function files(directory){return readdirSync(new URL(directory,root),{withFileTypes:true}).flatMap(e=>e.isDirectory()?files(directory+e.name+'/'):[directory+e.name]);}
const baseline={schemaVersion:1,id:'legacy-trainer-2d-v1',capturedDate:'2026-11-16',
  scope:'Immutable current app/data hashes plus all 27 default rankings and 14 full trajectories. Numerical reference, not measured flight data.',
  integrator:{method:'semi-implicit Euler',dtS:.01},numericTolerance:{absolute:1e-9,relative:1e-10},
  heightDefinition:'Legacy heightM starts at zero and reaches 15 m. It is the solver reference height; not a whole-aircraft geometric obstacle-clearance claim.',
  optimization,scenarios,
  sourceSha256:Object.fromEntries(files('dist/').sort().map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')]))};
writeFileSync(new URL('tests/fixtures/legacy-trainer-v1.json',root),JSON.stringify(baseline,null,2)+'\n',{flag:'wx'});
console.log(`Frozen ${Object.keys(baseline.sourceSha256).length} existing app/data files, 27 rankings, 14 trajectories.`);
