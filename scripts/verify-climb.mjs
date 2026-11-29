import {readFileSync,writeFileSync,readdirSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
const root=new URL('../',import.meta.url),model=createCalmClimb(calibrated);
const runs=[.0025,.00125,.000625].map(airStepS=>runCalmClimb(model,{airStepS}));
const finest=runs.at(-1),gates={clearanceTimeS:.02,clearanceDistanceM:.05,terminalPositionM:.02,terminalRateRadS:.002};
const differences=runs.slice(0,-1).map(r=>{
  if(!r.ok||!finest.ok)return {passes:false,reason:r.reason??finest.reason};
  const d={airStepS:r.integration.airStepS,clearanceTimeS:Math.abs(r.clearanceEvent.timeBracketS[1]-finest.clearanceEvent.timeBracketS[1]),
    clearanceDistanceM:Math.abs(r.clearanceEvent.positionWorldM[0]-finest.clearanceEvent.positionWorldM[0]),
    terminalPositionM:Math.max(...r.state.positionWorldM.map((v,i)=>Math.abs(v-finest.state.positionWorldM[i]))),
    terminalRateRadS:Math.max(...r.state.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-finest.state.angularVelocityBodyRadS[i])))};
  return {...d,passes:Object.keys(gates).every(k=>d[k]<=gates[k])};
});
const failures=[runCalmClimb(model,{maxTimeS:4}),runCalmClimb(createCalmClimb(calibrated,{powerLimitW:0}),{maxTimeS:2})];
const paths=[...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),
  'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json','tests/calm-climb.test.mjs','tests/aircraft-clearance.test.mjs','scripts/verify-climb.mjs',
  'simulation/preview/replay-model.js','simulation/preview/climb-view.js','simulation/preview/index.html','tests/climb-replay.test.mjs','scripts/serve-climb-preview.mjs'];
const passes=runs.every(r=>r.ok&&r.fullyCalibrated&&r.clearance.cleared&&r.sustained&&r.state.timeS-r.clearanceEvent.timeBracketS[1]>=.5-1e-8)&&differences.every(d=>d.passes)&&failures.every(r=>!r.ok&&!r.clearance.cleared);
const report={schemaVersion:1,stage:'Calm sustained climb and conservative whole-aircraft 15 m plane clearance',passes,gates,runs,differences,failures,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  limitations:['Fixed empty trainer; calm sea-level air only.','Horizontal clearance plane, not a finite obstacle or runway-end wall.','Conservative envelope and assumed propulsion/gear, not measured validation.','Accepted output and RK stages checked; no continuous-time collision guarantee.']};
writeFileSync(new URL('docs/flight-climb-verification.json',root),JSON.stringify(report)+'\n');
// Compact replay: every accepted 10 ms state, no display interpolation or enlarged aircraft.
const r=runs[0],replay={schemaVersion:1,ok:r.ok,reason:r.reason,version:r.modelVersion,mission:r.mission,envelope:r.envelope,
  sustained:r.sustained,clearanceEvent:r.clearanceEvent,measuredValidation:false,sourceSha256:report.sourceSha256,
  trace:r.trace.map(t=>({timeS:t.timeS,phase:t.phase,state:t.state,airspeedMs:t.airspeedMs,energyWh:t.energyWh,clearance:t.clearance}))};
if(passes)writeFileSync(new URL('simulation/preview/climb-replay.json',root),JSON.stringify(replay)+'\n');
console.log(JSON.stringify({passes,differences,runs:runs.map(r=>({ok:r.ok,reason:r.reason,sustained:r.sustained,clearanceTime:r.clearanceEvent?.timeBracketS,clearanceDistanceM:r.clearanceEvent?.positionWorldM[0],terminal:r.state,minimumHeightM:r.clearance.minimumHeightM,energyWh:r.energyWh}))},null,2));
if(!passes)process.exitCode=1;
