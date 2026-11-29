import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {atmosphere,conditions} from '../dist/flight-physics.js';

// The runway frame is forward/right/down, with a positive grade climbing in +x.
export function runwayWeightN(weightN,grade){
  if(!Number.isFinite(weightN)||weightN<=0||!Number.isFinite(grade))throw new RangeError('Finite runway grade and positive weight required.');
  if(grade===0)return [0,0,weightN];
  const normal=weightN/Math.hypot(1,grade);
  return [-grade*normal,0,normal];
}

export function fieldAir({temperatureC,altitudeM}){
  const field=conditions({temperatureC,altitudeM});
  const air=atmosphere(field.altitudeM,field.temperatureC);
  return {densityKgM3:air.density,dynamicViscosityPaS:air.viscosity,pressurePa:air.pressurePa};
}

export function fieldEnvironmentAt(environment,state,shear){
  if(!shear)return environment;
  const [x,,down]=state.positionWorldM;
  const ramp=(distance,scale)=>-Math.expm1(-Math.max(0,distance)/scale);
  const wind=environment.windWorldMs;
  const delta=shear.rightWindMs*ramp(x,shear.distanceScaleM)*ramp(-down,shear.heightScaleM);
  return delta===0?environment:{...environment,windWorldMs:[wind[0],wind[1]+delta,wind[2]]};
}

export function stageFieldConditions(runtime){
  const fieldSource=[runwayWeightN,fieldEnvironmentAt].map(fn=>'export '+fn.toString()).join('\n\n');
  writeFileSync(path.join(runtime,'field-conditions.js'),fieldSource+'\n');
  const importField="import {fieldEnvironmentAt} from './field-conditions.js';\n";
  change('calm-takeoff.js',[
    ["'centerlineGuidance'].includes(key)","'centerlineGuidance','fieldConditions'].includes(key)"],
    ['centerlineGuidance=null}=options;', 'centerlineGuidance=null,fieldConditions=null}=options;'],
    ['  const environment=groundEffect||installation?freeze({...CALM_ENVIRONMENT,',
      '  const environment=groundEffect||installation||fieldConditions?.air?freeze({...CALM_ENVIRONMENT,...fieldConditions?.air,'],
    ['  const model=freeze({version:', '  const weightWorldN=runwayWeightN(bench.body.massKg*bench.gravityMs2,fieldConditions?.grade??0);\n  const model=freeze({fieldConditions,weightWorldN,version:'],
    ['  const environment=steadyClimbEnvironment(model.environment,takeoffCrosswindMs);',
      '  const environment=steadyClimbEnvironment(model.environment,takeoffCrosswindMs);\n  const sampleAir=state=>fieldEnvironmentAt(environment,state,model.fieldConditions?.shear);'],
    ['const v=snapshot(model,s,actuators,environment,noseSteeringRad);','const v=snapshot(model,s,actuators,sampleAir(s),noseSteeringRad);'],
    ['const before=snapshot(model,s,actuators,environment,noseSteeringRad);','const tickAir=sampleAir(s),before=snapshot(model,s,actuators,tickAir,noseSteeringRad);'],
    ['commandForEnvironment(model,s,actuators,phase,null,environment,handoff,noseSteeringRad);',
      'commandForEnvironment(model,s,actuators,phase,null,tickAir,handoff,noseSteeringRad);'],
    ['        let air;', '        const stageAir=sampleAir(stage);\n        let air;'],
    ['calibratedAirLoads(model.bench.air,stage,environment,achieved)','calibratedAirLoads(model.bench.air,stage,stageAir,achieved)'],
    ['propulsionLoads(model.propulsion,stage,environment,achieved.throttle)','propulsionLoads(model.propulsion,stage,stageAir,achieved.throttle)'],
    ['forceWorldN:[0,0,model.bench.body.massKg*model.bench.gravityMs2]','forceWorldN:model.weightWorldN'],
    ['const now=snapshot(model,s,actuators,environment,noseSteeringRad);','const now=snapshot(model,s,actuators,sampleAir(s),noseSteeringRad);'],
  ]);
  change('calm-climb.js',[
    ['  const t=model.takeoff,bench=t.bench,m=model.mission,dt=t.controller.periodS;',
      '  const t=model.takeoff,bench=t.bench,m=model.mission,dt=t.controller.periodS;\n  const sampleAir=state=>fieldEnvironmentAt(environment,state,t.fieldConditions?.shear);'],
    ["      const guidance=climbGuidance(model,s,integrals,environment),initialCommand=takeoffCommand(t,s,actuators,'airborne',guidance,environment);",
      "      const tickAir=sampleAir(s),guidance=climbGuidance(model,s,integrals,tickAir),initialCommand=takeoffCommand(t,s,actuators,'airborne',guidance,tickAir);"],
    ['refineClimbLateralCommand(bench,s,environment,actuators,guidedCommand)','refineClimbLateralCommand(bench,s,tickAir,actuators,guidedCommand)'],
    ['        const air=calibratedAirLoads(bench.air,stage,environment,achieved),prop=propulsionLoads(t.propulsion,stage,environment,achieved.throttle);',
      '        const stageAir=sampleAir(stage);\n        const air=calibratedAirLoads(bench.air,stage,stageAir,achieved),prop=propulsionLoads(t.propulsion,stage,stageAir,achieved.throttle);'],
    ['const f=flight(model,stage,environment);','const f=flight(model,stage,stageAir);'],
    ['forceWorldN:[0,0,bench.body.massKg*bench.gravityMs2]','forceWorldN:t.weightWorldN'],
    ['const f=flight(model,s,environment),clearance=','const recordedAir=sampleAir(s),f=flight(model,s,recordedAir),clearance='],
    ['flight(model,trace.at(-1).state,environment).gammaDeg','flight(model,trace.at(-1).state,tickAir).gammaDeg'],
    ['calibratedAirLoads(bench.air,s,environment,actuators),propulsion:propulsionLoads(t.propulsion,s,environment,actuators.throttle)',
      'calibratedAirLoads(bench.air,s,recordedAir,actuators),propulsion:propulsionLoads(t.propulsion,s,recordedAir,actuators.throttle)'],
  ]);

  function change(name,replacements){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(source.split(before).length,2,'Field conditions insertion point changed: '+before);
      source=source.replace(before,after);
    }
    const importLine=name==='calm-takeoff.js'?importField.replace('{fieldEnvironmentAt}','{runwayWeightN,fieldEnvironmentAt}'):importField;
    writeFileSync(file,importLine+source);
  }
}
