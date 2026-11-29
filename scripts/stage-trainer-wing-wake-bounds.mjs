import assert from 'node:assert/strict';
import {copyFileSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {basePatches,repo} from './stage-trainer-research.mjs';
import {stageBenchPower} from './stage-trainer-bench-power.mjs';

export const wingWakePatches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

export function stageWingWakeBounds(runtime){
  stageBenchPower(runtime);
  for(const file of ['trainer-forward-propeller','trainer-wing-wake-profile','trainer-wing-wake-bounds']){
    copyFileSync(path.join(repo,'simulation',file+'.mjs'),path.join(runtime,file+'.js'));
  }
  edit('trainer-propulsion.js',[
    ["import {airRelativeVelocityBody}","import {forwardPropellerPoint} from './trainer-forward-propeller.js';\nimport {airRelativeVelocityBody}"],
    ['  const battery=model.pack?', `  const nominalShaftPowerW=electricalPowerW*model.motorEfficiency;
  const forward=forwardPropellerPoint(model.benchPower.forward,axial,nominalShaftPowerW,rho,model.diameterM);
  if(forward){
    rpm+=forward.weight*(forward.rpm-rpm);
    thrust+=forward.weight*(forward.thrustN-thrust);
    shaftPowerW+=forward.weight*(nominalShaftPowerW-shaftPowerW);
    diskPowerW=thrust*(axial+induced(thrust));
    if(diskPowerW>shaftPowerW)throw new RangeError('Forward propeller momentum power exceeds shaft power.');
  }
  const battery=model.pack?`],
  ]);
  edit('trainer-installation.js',[
    ["import {wakeProfileAt}",`import {createWingWakeProfile} from './trainer-wing-wake-profile.js';
import {scaleWakeExcess,wingWakeBoundAt} from './trainer-wing-wake-bounds.js';
import {LOW_ADVANCE_WAKE,wakeProfileAt}`],
    ['const rad = Math.PI/180;',`const rad = Math.PI/180;
const wingWakeAt=createWingWakeProfile(LOW_ADVANCE_WAKE.observed);
const rotationStart=new WeakMap();
export function markWingWakeRotation(installation,timeS){
  if(installation?.wingWakeBound)rotationStart.set(installation,timeS);
}`],
    ["'tailSwirl','finSwirlTransport'].includes(key)", "'tailSwirl','finSwirlTransport','wingWakeBound'].includes(key)"],
    ['    const sampleAxial = (pointM,wingShiftM=0)=>{',`    const rotationTime=rotationStart.get(model);
    const budget=model.wingWakeBound?wingWakeBoundAt(model.wingWakeBound,prop.axialAirspeedMs,
      rotationTime===undefined?null:state.timeS-rotationTime):null;
    const diskArea=Math.PI*(propulsion.diameterM/2)**2;
    const wingInduced=budget?.thrustRatio===1||!budget?prop.inducedVelocityMs:
      Math.sqrt(prop.axialAirspeedMs**2/4+prop.thrustN*budget.thrustRatio/(2*rho*diskArea))-prop.axialAirspeedMs/2;
    const sampleAxial = (pointM,wingShiftM=0,atWing=false)=>{`],
    ['const wake = axialWakeAt(x,propulsion.diameterM/2,prop.axialAirspeedMs,prop.inducedVelocityMs);',
      'const wake = axialWakeAt(x,propulsion.diameterM/2,prop.axialAirspeedMs,atWing?wingInduced:prop.inducedVelocityMs);'],
    [`      const profile = wakeProfileAt({distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake});
      return {increaseMs:profile(radialDistance),nominalIncreaseMs};`,`      const args={distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake};
      const prior=wakeProfileAt(args);
      const profile=atWing?wingWakeAt({...args,prior}):prior;
      const excess=profile(radialDistance);
      return {increaseMs:atWing?scaleWakeExcess(prop.axialAirspeedMs,excess,budget.momentumFraction):excess,nominalIncreaseMs};`],
    ['state,table:model.table,propulsion,prop,sampleAxial}) : null;',`state,table:model.table,propulsion,prop,sampleAxial}) : null;
    const wingRedirect=budget&&redirect?createWakeRedirectionSampler({mode:model.wakeRedirection,
      state,table:model.table,propulsion,prop,sampleAxial:(point,shift)=>sampleAxial(point,shift,true)}):null;`],
    ['const sample = redirect(pointM);', "const sample = (name==='wing'&&wingRedirect?wingRedirect:redirect)(pointM);"],
    ['const sample = sampleAxial(pointM);', "const sample = sampleAxial(pointM,0,name==='wing'&&!!budget);"],
    ['        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);',`        if(environment.auditWingWake&&name==='wing'){
          const detail=diagnostics.wingWakeAudit??={forceBodyN:[0,0,0],innerAxialAreaMsM2:0};
          detail.forceBodyN=add(detail.forceBodyN,after.map((value,i)=>value-before[i]));
          if(Math.abs(pointM[1]-propulsion.offsetBodyM[1])<=propulsion.diameterM/2)detail.innerAxialAreaMsM2+=velocity[0]*areaM2;
        }
        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);`],
  ]);
  edit('calm-takeoff.js',[
    ['import {createTrainerInstallation}', 'import {createTrainerInstallation,markWingWakeRotation}'],
    ['  record();','  markWingWakeRotation(environment.installation,undefined);\n  record();'],
    ['        handoff={timeS:s.timeS,','        markWingWakeRotation(environment.installation,s.timeS);\n        handoff={timeS:s.timeS,'],
  ]);
  function edit(name,edits){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of edits){
      assert.equal(source.split(before).length,2,'Missing or ambiguous wing-bound insertion point: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

