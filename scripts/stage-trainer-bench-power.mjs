import assert from 'node:assert/strict';
import {cpSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {repo} from './stage-trainer-research.mjs';

export function stageBenchPower(runtime){
  cpSync(path.join(repo,'simulation','trainer-bench-power.mjs'),path.join(runtime,'trainer-bench-power.js'));
  change('trainer-propulsion.js',[
    ["import {airRelativeVelocityBody} from './rigid-body.js';",
      "import {airRelativeVelocityBody} from './rigid-body.js';\nimport {benchOperatingPoint,createPackLimit,packAtTerminalPower} from './trainer-bench-power.js';"],
    ['createTrainerPropulsion(trainer,{powerLimitW=350}={})',
      'createTrainerPropulsion(trainer,{powerLimitW=350,benchPower=null}={})'],
    ['  const m=freeze({version:PROPULSION_VERSION,',
      '  const pack=benchPower?createPackLimit(benchPower.pack,benchPower.limits,powerLimitW,5):null;\n'+
      '  const deliveredPowerLimitW=pack?.motorLimitW??powerLimitW;\n'+
      '  const m=freeze({pack,deliveredPowerLimitW,benchPower,version:PROPULSION_VERSION,'],
    ['electricalPowerW=Math.min(model.powerLimitW,model.ratedElectricalPowerW*throttle);',
      'electricalPowerW=Math.min(model.deliveredPowerLimitW,model.ratedElectricalPowerW*throttle);'],
    ['  const shaftPowerW=electricalPowerW*model.motorEfficiency,diskPowerW=shaftPowerW*model.diskPowerFactor,area=Math.PI*(model.diameterM/2)**2;',
      '  const area=Math.PI*(model.diameterM/2)**2;\n  let shaftPowerW=electricalPowerW*model.motorEfficiency,diskPowerW=shaftPowerW*model.diskPowerFactor;'],
    ['  const rpm=model.ratedRpm*Math.sqrt(electricalPowerW/model.ratedElectricalPowerW),omega=rpm*Math.PI/30;',
      '  let rpm=model.ratedRpm*Math.sqrt(electricalPowerW/model.ratedElectricalPowerW);\n'+
      '  const bench=model.benchPower?benchOperatingPoint(model.benchPower.table,model.benchPower.blend,axial,electricalPowerW,rho,model.diameterM):null;\n'+
      '  if(bench){\n'+
      '    rpm+=bench.weight*(bench.rpm-rpm);\n'+
      '    thrust+=bench.weight*(bench.thrustN-thrust);\n'+
      '    shaftPowerW+=bench.weight*(bench.shaftPowerW-shaftPowerW);\n'+
      '    diskPowerW=thrust*(axial+induced(thrust));\n'+
      '    if(diskPowerW>shaftPowerW)throw new RangeError("Propeller momentum power exceeds shaft power.");\n'+
      '  }\n'+
      '  const battery=model.pack?packAtTerminalPower(model.pack,electricalPowerW+model.avionicsPowerW):null;\n'+
      '  const omega=rpm*Math.PI/30;'],
    ['return {forceBodyN,momentBodyNm,thrustN:thrust,',
      'return {benchWeight:bench?.weight??0,battery,forceBodyN,momentBodyNm,thrustN:thrust,'],
  ]);
  change('calm-takeoff.js',[
    ["import {createActuatorState,actuatorRamp", "import {packAtTerminalPower} from './trainer-bench-power.js';\nimport {createActuatorState,actuatorRamp"],
    ["'centerlineGuidance'].includes(key)","'centerlineGuidance','benchPower'].includes(key)"],
    ['centerlineGuidance=null}=options;', 'centerlineGuidance=null,benchPower=null}=options;'],
    ['createTrainerPropulsion(bench.air.trainer,{powerLimitW})',
      'createTrainerPropulsion(bench.air.trainer,{powerLimitW,benchPower})'],
    ['cap=model.propulsion.powerLimitW/rating','cap=model.propulsion.deliveredPowerLimitW/rating'],
    ['const power=t=>Math.min(model.propulsion.powerLimitW,','const power=t=>Math.min(model.propulsion.deliveredPowerLimitW,'],
    ['  let joules=0;for(let i=1;i<times.length;i++)joules+=(times[i]-times[i-1])*(power(times[i])+power(times[i-1]))/2;',
      '  let joules=0;\n'+
      '  for(let i=1;i<times.length;i++){\n'+
      '    const a=times[i-1],b=times[i],pa=power(a),pb=power(b);\n'+
      '    joules+=(b-a)*(pa+pb)/2;\n'+
      '    if(model.propulsion.pack){\n'+
      '      // The terminal power ramps linearly between the actuator and ceiling knots.\n'+
      '      // Three-point quadrature adds internal resistive loss to stored energy used.\n'+
      '      const mid=(pa+pb)/2,offset=(pb-pa)*Math.sqrt(3/5)/2;\n'+
      '      const loss=p=>packAtTerminalPower(model.propulsion.pack,p).lossW;\n'+
      '      joules+=(b-a)*(5*loss(mid-offset)+8*loss(mid)+5*loss(mid+offset))/18;\n'+
      '    }\n'+
      '  }'],
  ]);

  function change(name,replacements){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(source.split(before).length,2,'Bench power insertion point changed: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}
