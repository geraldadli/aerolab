import {readFileSync,writeFileSync} from 'node:fs';
import {createHash} from 'node:crypto';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {createCalmTakeoff,runCalmTakeoff} from '../simulation/runtime/calm-takeoff.js';
import {ACTUATOR_LIMITS} from '../simulation/runtime/flight-actuators.js';
const root=new URL('../',import.meta.url),model=createCalmTakeoff(calibrated);
const acceleration=runCalmTakeoff(model,{stopAfter:'acceleration'}),rotation=runCalmTakeoff(model,{stopAfter:'rotation'});
const runs=[.0005,.00025,.000125].map(maxSubstepS=>runCalmTakeoff(model,{maxSubstepS}));
const failures=[0,35].map(powerLimitW=>({powerLimitW,result:runCalmTakeoff(createCalmTakeoff(calibrated,{powerLimitW}),{maxTimeS:2})}));
const finest=runs.at(-1),gates={liftoffTimeS:.02,relativeDistance:.005,terminalPositionM:.02,terminalRateRadS:.002};
const differences=runs.slice(0,2).map(r=>{
  if(!r.ok||!finest.ok)return {passes:false,reason:r.reason??finest.reason};
  const d={maxSubstepS:r.integration.maxSubstepS,liftoffTimeS:Math.abs(r.liftoff.timeBracketS[1]-finest.liftoff.timeBracketS[1]),
    relativeLiftoffDistance:Math.abs(r.liftoff.positionWorldM[0]-finest.liftoff.positionWorldM[0])/finest.liftoff.positionWorldM[0],
    relativeTerminalDistance:Math.abs(r.state.positionWorldM[0]-finest.state.positionWorldM[0])/finest.state.positionWorldM[0],
    maxTerminalPositionM:Math.max(...r.state.positionWorldM.map((v,i)=>Math.abs(v-finest.state.positionWorldM[i]))),
    maxTerminalRateRadS:Math.max(...r.state.angularVelocityBodyRadS.map((v,i)=>Math.abs(v-finest.state.angularVelocityBodyRadS[i])))};
  return {...d,passes:d.liftoffTimeS<=gates.liftoffTimeS&&d.relativeLiftoffDistance<=gates.relativeDistance&&d.relativeTerminalDistance<=gates.relativeDistance&&d.maxTerminalPositionM<=gates.terminalPositionM&&d.maxTerminalRateRadS<=gates.terminalRateRadS};
});
function validateRun(r){
  if(!r.ok||!r.rotationEstablished||!r.liftoff||!r.diagnostics.calibratedRotation)return false;
  for(let i=0;i<r.trace.length;i++){
    const t=r.trace[i];if(t.propulsion.electricalPowerW>350||t.contacts.some(c=>c.normalN<0)||t.phase!=='accelerate'&&t.air.calibrationWeight!==1)return false;
    for(const [k,l] of Object.entries(ACTUATOR_LIMITS)){
      if(t.actuators[k]<l.min||t.actuators[k]>l.max)return false;
      if(i&&Math.abs(t.actuators[k]-r.trace[i-1].actuators[k])>l.rate*(t.timeS-r.trace[i-1].timeS)+1e-9)return false;
    }
  }
  return r.rotation.timeS<r.rotationEstablished.timeS&&r.rotationEstablished.timeS<r.liftoff.timeBracketS[1]&&r.state.timeS-r.liftoff.timeBracketS[1]>=.25&&
    -r.state.positionWorldM[2]>=.5&&r.state.velocityWorldMs[2]<0&&r.trace.at(-1).contacts.every(c=>c.gapM>=.1&&c.normalN===0);
}
const passes=acceleration.ok&&acceleration.rotation===null&&rotation.ok&&rotation.liftoff===null&&runs.every(validateRun)&&differences.every(d=>d.passes)&&failures.every(f=>!f.result.ok&&f.result.liftoff===null&&f.result.reason);
const paths=['simulation/runtime/trainer-propulsion.js','simulation/runtime/flight-actuators.js','simulation/runtime/calm-takeoff.js',
  'simulation/runtime/calibrated-air.js','simulation/runtime/calibrated-gear.js','simulation/runtime/calibrated-ground.js','simulation/runtime/rigid-body.js','simulation/runtime/wheel-contact.js',
  'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json','tests/propulsion-actuators.test.mjs','tests/calm-takeoff.test.mjs','scripts/verify-takeoff.mjs'];
const report={schemaVersion:1,stage:'1D bounded calm-air acceleration, rotation and initial liftoff',passes,gates,
  acceleration,rotation,runs,differences,failures,
  sourceSha256:Object.fromEntries(paths.map(p=>[p,createHash('sha256').update(readFileSync(new URL(p,root))).digest('hex')])),
  limitations:['Illustrative empty trainer, calm sea-level air and a flat dry runway only.','Idealized actuator disk and assumed RPM/power map, without measured propulsion validation.','No propwash, P-factor, rotor spin-up/gyroscopic inertia, windmilling or ground effect.',
    'Target is sustained separation and 0.5 m CG height, not 15 m or complete-aircraft obstacle clearance.','No production integration, crosswind/payload acceptance or measured flight accuracy claim.']};
writeFileSync(new URL('docs/flight-takeoff-verification.json',root),JSON.stringify(report,null,2)+'\n');
const first=runs[0];console.log(JSON.stringify({passes,acceleration:{timeS:acceleration.state.timeS,speedMs:acceleration.trace.at(-1).airspeedMs},rotation:first.rotation,rotationEstablished:first.rotationEstablished,liftoff:first.liftoff,
  terminal:{timeS:first.state.timeS,positionWorldM:first.state.positionWorldM,velocityWorldMs:first.state.velocityWorldMs,energyWh:first.energyWh},differences,failures:failures.map(f=>({powerLimitW:f.powerLimitW,reason:f.result.reason}))},null,2));
if(!passes)process.exitCode=1;
