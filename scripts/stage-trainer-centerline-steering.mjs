import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';

export const steeringProfile=Object.freeze({
  minSpeedMs:.5,maxSteeringDeg:4,steeringRateDegS:40,headingGain:1.6,yawDampingS:.24,
});

// Apply steering at the tire axis inside the contact integration, using the same
// normal loads, friction ellipse and contact guards as the fixed-wheel model.
export function stageCenterlineSteering(runtime){
  const p=JSON.stringify(steeringProfile);
  change('wheel-contact.js',[
    ['// Compliant flat-runway contact. No tyre spin/static friction/steering/controller.',
      '// Compliant flat-runway contact with an optional nose-wheel steering angle.'],
    ['export function wheelContactLoads(model,input,runwayDownM=0){',
      'export function wheelContactLoads(model,input,runwayDownM=0,noseSteeringRad=0){'],
    ["  requireModel(model);finite(runwayDownM,'Runway datum');",
      "  requireModel(model);finite(runwayDownM,'Runway datum');finite(noseSteeringRad,'Nose steering');"],
    ['      const direction=bodyToWorld(q,[Math.cos(w.headingRad),Math.sin(w.headingRad),0])',
      "      const heading=w.headingRad+(w.id==='nose'?noseSteeringRad:0);\n      const direction=bodyToWorld(q,[Math.cos(heading),Math.sin(heading),0])"],
    ['  const h=dtS/n,events=[];let s=state,previous=wheelContactLoads(model,s,datum);',
      '  const steer=options.noseSteeringAtTime??(()=>0);\n  const h=dtS/n,events=[];let s=state,previous=wheelContactLoads(model,s,datum,steer(s.timeS));'],
    ['const wheel=wheelContactLoads(model,stage,datum)', 'const wheel=wheelContactLoads(model,stage,datum,steer(stage.timeS))'],
    ['const current=wheelContactLoads(model,s,datum)', 'const current=wheelContactLoads(model,s,datum,steer(s.timeS))'],
  ]);

  change('calm-takeoff.js',[
    ['known=new WeakSet(),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));',
      'known=new WeakSet(),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));\nconst centerlineSteering='+p+';'],
    ['function snapshot(model,state,actuators,environment=model.environment){',
      'function snapshot(model,state,actuators,environment=model.environment,noseSteeringRad=0){'],
    ['wheelContactLoads(model.bench.gearProfile.gear,state)',
      'wheelContactLoads(model.bench.gearProfile.gear,state,0,noseSteeringRad)'],
    ['phase,guidance,environment,handoff=null){\n  const v=snapshot(model,state,actuators,environment)',
      'phase,guidance,environment,handoff=null,noseSteeringRad=0){\n  const v=snapshot(model,state,actuators,environment,noseSteeringRad)'],
    ['  let centerline=null;', '  let centerline=null,noseSteeringTargetRad=0;'],
    ["if(line&&phase==='accelerate'&&v.speed>=line.minSpeedMs){",
      "if(line&&phase==='accelerate'&&v.speed>=(line.noseWheel?centerlineSteering.minSpeedMs:line.minSpeedMs)){"],
    ['    yawAcceleration=clamp(line.rateGainPerS*(targetYawRateRadS-w[2]),-line.maxYawAccelerationRadS2,line.maxYawAccelerationRadS2);',
      '    if(line.noseWheel){\n'+
      '      const steering=centerlineSteering;\n'+
      '      const limit=steering.maxSteeringDeg*rad;\n'+
      '      noseSteeringTargetRad=clamp(steering.headingGain*(headingTargetRad-yaw)-steering.yawDampingS*w[2],-limit,limit);\n'+
      '    }else{\n'+
      '      yawAcceleration=clamp(line.rateGainPerS*(targetYawRateRadS-w[2]),-line.maxYawAccelerationRadS2,line.maxYawAccelerationRadS2);\n'+
      '    }'],
    ['return {requested,commandPhase:phase,centerline,betaFeedbackRadS2,',
      'return {requested,commandPhase:phase,centerline,noseSteeringTargetRad,betaFeedbackRadS2,'],
    ['  let rotation=null,handoff=null,liftoff=null,',
      '  let noseSteeringRad=0;\n  let rotation=null,handoff=null,liftoff=null,'],
    ['    const v=snapshot(model,s,actuators,environment);',
      '    const v=snapshot(model,s,actuators,environment,noseSteeringRad);'],
    ['trace.push({timeS:s.timeS,phase,state:s,actuators,command,',
      'trace.push({timeS:s.timeS,phase,state:s,actuators,command,noseSteeringRad,'],
    ['const before=snapshot(model,s,actuators,environment);',
      'const before=snapshot(model,s,actuators,environment,noseSteeringRad);'],
    ['commandForEnvironment(model,s,actuators,phase,null,environment,handoff);ramp=actuatorRamp(actuators,command.requested,dt);',
      'commandForEnvironment(model,s,actuators,phase,null,environment,handoff,noseSteeringRad);ramp=actuatorRamp(actuators,command.requested,dt);\n'+
      '      const initialNoseSteeringRad=noseSteeringRad;\n'+
      '      const noseSteeringAtTime=timeS=>{\n'+
      '        const reach=centerlineSteering.steeringRateDegS*rad*clamp(timeS-startTime,0,dt);\n'+
      '        return initialNoseSteeringRad+clamp(command.noseSteeringTargetRad-initialNoseSteeringRad,-reach,reach);\n'+
      '      };'],
    ['      },{maxSubstepS});','      },{maxSubstepS,noseSteeringAtTime});'],
    ['s=result.state;actuators=ramp.achieved;','s=result.state;actuators=ramp.achieved;noseSteeringRad=noseSteeringAtTime(startTime+dt);'],
    ['const now=snapshot(model,s,actuators,environment);',
      'const now=snapshot(model,s,actuators,environment,noseSteeringRad);'],
  ]);

  function change(name,replacements){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(source.split(before).length,2,'Steering insertion point changed: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}
