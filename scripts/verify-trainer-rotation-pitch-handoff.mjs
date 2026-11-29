import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath='docs/trainer-rotation-sideslip-feedback.json';
const throttlePath='docs/trainer-late-throttle-earlier-verification.json';
const inputs={
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const readRepo=file=>read(path.join(repo,file));
const degrees=180/Math.PI;
const feedback={gainPerS2:12,maxYawAccelerationRadS2:.35};
const experiment={blendTimeS:.06,observationS:.4,rampFloorDeg:-2.5,policies:['smooth','full-nose-up','bounded-ramp']};

function stageThrottle(runtime,settings) {
  const constants = JSON.stringify(settings);
  change('calm-takeoff.js',[
    ["'installationTable','installationOptions'].includes(key)", "'installationTable','installationOptions','lateThrottle'].includes(key)"],
    ['installationOptions=null}=options;', `installationOptions=null,lateThrottle=null}=options;
  if (lateThrottle!==null&&(!Number.isFinite(lateThrottle.startMs)||lateThrottle.startMs<3||lateThrottle.startMs>=11||
      !Number.isFinite(lateThrottle.powerFraction)||lateThrottle.powerFraction<=0||lateThrottle.powerFraction>=1)) {
    throw new RangeError('Invalid late ground-roll throttle schedule.');
  }`],
    ['lateralControlEnableMs:7}', `lateralControlEnableMs:7,lateThrottle,groundPitch:${constants}}`],
    ['  const pitchTarget=guidance?',`  const g=c.groundPitch, groundFeedback=phase==='accelerate'&&v.speed>=g.enableMs;
  let loadBiasDeg=0;
  if(groundFeedback){
    const nose=v.wheel.contacts.find(w=>w.id==='nose').normalN;
    const main=Math.min(...v.wheel.contacts.filter(w=>w.id!=='nose').map(w=>w.normalN));
    const shortage=load=>Math.max(0,g.loadTargetN-load);
    loadBiasDeg=clamp(g.loadGainDegPerN*(shortage(main)-shortage(nose)),-g.pitchTargetLimitDeg,g.pitchTargetLimitDeg);
  }
  const pitchTarget=guidance?`],
    ["phase==='accelerate'?0:phase==='rotate'?c.rotationPitchDeg*rad", "phase==='accelerate'?loadBiasDeg*rad:phase==='rotate'?c.rotationPitchDeg*rad"],
    ["if(phase!=='accelerate')target[1]-=v.wheel.momentBodyNm[1];", "if(phase!=='accelerate'||groundFeedback)target[1]-=v.wheel.momentBodyNm[1];"],
    ['  if(guidance)requested.throttle=guidance.throttle;', `  if(guidance)requested.throttle=guidance.throttle;
  if(phase==='accelerate'&&c.lateThrottle){
    const available=model.propulsion.powerLimitW/model.propulsion.ratedElectricalPowerW;
    // At a capped power setting, avoid hidden throttle travel above the cap.
    requested.throttle=available*(v.speed>=c.lateThrottle.startMs?c.lateThrottle.powerFraction:1);
  }`],
    ['  if(v.speed>=c.lateralControlEnableMs){',`  if(groundFeedback){
    const trim={aileronDeg:actuators.aileronDeg,rudderDeg:actuators.rudderDeg};
    const m0=aero({...trim,elevatorDeg:0})[1], slope=aero({...trim,elevatorDeg:1})[1]-m0;
    if(slope>=-1e-9)throw new RangeError('Insufficient ground elevator authority.');
    requested.elevatorDeg=clamp((target[1]-m0)/slope,-g.elevatorLimitDeg,g.elevatorLimitDeg);
  }
  if(v.speed>=c.lateralControlEnableMs){`],
    ['  }\n  return {requested,pitchTargetDeg:',`  }else if(phase==='accelerate'&&v.speed>=g.enableMs){
    const neutral={elevatorDeg:requested.elevatorDeg,aileronDeg:0,rudderDeg:0};
    const yaw0=aero(neutral)[2], yawPerDeg=aero({...neutral,rudderDeg:1})[2]-yaw0;
    if(Math.abs(yawPerDeg)<1e-9)throw new RangeError('Insufficient ground rudder authority.');
    requested.rudderDeg=(target[2]-yaw0)/yawPerDeg;
  }
  return {requested,pitchTargetDeg:`],
    ['events.push(...result.events);','events.push(...result.events.map(event=>({...event,phase})));'],
  ]);
  change('wheel-contact.js',[
    ['    current.contacts.forEach((c,j)=>{if',`    current.contacts.forEach((c,j)=>{
      if(previous.contacts[j].loaded&&!c.loaded)events.push({wheel:c.id,type:'unload',timeBracketS:[before,s.timeS],state:s});
    });
    current.contacts.forEach((c,j)=>{if`],
    ["type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS]}",
      "type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS],state:s}"],
  ]);

  function change(name,replacements) {
    const file = path.join(runtime,name);
    let text = readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(text.split(before).length,2,'Throttle insertion point changed: '+before);
      text = text.replace(before,after);
    }
    writeFileSync(file,text);
  }
}


function stageRotationAudit(runtime,settings) {
  stageThrottle(runtime,settings);
  const file=path.join(runtime,'calm-takeoff.js');
  let js=readFileSync(file,'utf8');
  const replace=(a,b)=>{
    assert.equal(js.split(a).length,2,'Rotation audit insertion point changed: '+a);
    js=js.replace(a,b);
  };
  replace("'lateThrottle'].includes(key)","'lateThrottle','holdRotationPower'].includes(key)");
  replace('lateThrottle=null}=options;', 'lateThrottle=null,holdRotationPower=false}=options;');
  replace('lateralControlEnableMs:7,lateThrottle,','lateralControlEnableMs:7,lateThrottle,holdRotationPower,');
  replace('if(guidance)requested.throttle=guidance.throttle;',`if(guidance)requested.throttle=guidance.throttle;
  if(phase!=='accelerate'&&c.holdRotationPower)requested.throttle=
    c.lateThrottle.powerFraction*model.propulsion.powerLimitW/model.propulsion.ratedElectricalPowerW;`);
  replace('return {requested,pitchTargetDeg:', 'return {requested,commandPhase:phase,pitchTargetDeg:');
  replace('  const trace=[],events=[];','  let rejectedAirStage=null;\n  const trace=[],events=[];');
  replace('        const air=calibratedAirLoads(model.bench.air,stage,environment,achieved),prop=propulsionLoads(model.propulsion,stage,environment,achieved.throttle);',
    `        let air;
        try { air=calibratedAirLoads(model.bench.air,stage,environment,achieved); }
        catch(error){ rejectedAirStage={state:stage,actuators:achieved,phase,requested:command.requested,reason:error.message};throw error; }
        const prop=propulsionLoads(model.propulsion,stage,environment,achieved.throttle);`);
  replace('    trace,events,diagnostics:','    trace,events,rejectedAirStage,diagnostics:');
  writeFileSync(file,js);
}


function stageSideslip(runtime,settings) {
  stageRotationAudit(runtime,settings);
  const file = path.join(runtime,'calm-takeoff.js');
  let code = readFileSync(file,'utf8');
  function replace(before,after){
    assert.equal(code.split(before).length,2,'Sideslip feedback insertion point changed: '+before);
    code = code.replace(before,after);
  }
  replace('  const acceleration=[-c.rollAttitudeGain',
    `  const relativeAir=airRelativeVelocityBody(state,environment.windWorldMs);
  const beta=Math.atan2(relativeAir[1],Math.hypot(relativeAir[0],relativeAir[2]));
  // Positive sideslip means the air-relative path lies to the right of the nose.
  // A rightward correction aligns the nose with that path.
  const betaFeedbackRadS2=phase==='accelerate'?0:
    clamp(${feedback.gainPerS2}*beta,-${feedback.maxYawAccelerationRadS2},${feedback.maxYawAccelerationRadS2});
  const acceleration=[-c.rollAttitudeGain`);
  replace('-c.yawAttitudeGain*yaw-c.yawRateGain*w[2]];',
    '-c.yawAttitudeGain*yaw-c.yawRateGain*w[2]+betaFeedbackRadS2];');
  replace('return {requested,commandPhase:phase,pitchTargetDeg:',
    'return {requested,commandPhase:phase,betaFeedbackRadS2,pitchTargetDeg:');
  writeFileSync(file,code);
}


function stagePitchHandoff(runtime,settings){
  stageSideslip(runtime,settings);
  const file=path.join(runtime,'calm-takeoff.js');
  let js=readFileSync(file,'utf8');
  function replace(before,after){
    assert.equal(js.split(before).length,2,'Pitch handoff insertion point changed: '+before);
    js=js.replace(before,after);
  }
  replace("'holdRotationPower'].includes(key)","'holdRotationPower','pitchHandoffMode'].includes(key)");
  replace('holdRotationPower=false}=options;',
    `holdRotationPower=false,pitchHandoffMode='smooth'}=options;
  if(!${JSON.stringify(experiment.policies)}.includes(pitchHandoffMode))throw new RangeError('Unsupported pitch handoff.');`);
  replace('lateralControlEnableMs:7,lateThrottle,holdRotationPower,',
    'lateralControlEnableMs:7,lateThrottle,holdRotationPower,pitchHandoffMode,');
  replace('phase,guidance,environment){\n  const v=snapshot', 'phase,guidance,environment,handoff=null){\n  const v=snapshot');
  replace('  const pitchTarget=guidance?', '  const nominalPitchTarget=guidance?');
  replace('  const desiredQ=clamp(c.pitchAttitudeGain*(pitchTarget-pitch)',
    `  const blendProgress=handoff&&c.pitchHandoffMode!=='full-nose-up'?
    clamp((state.timeS-handoff.timeS)/${experiment.blendTimeS},0,1):1;
  const handoffBlend=blendProgress**2*(3-2*blendProgress);
  const pitchTarget=handoff&&handoffBlend<1?
    handoff.pitchRad+handoffBlend*(nominalPitchTarget-handoff.pitchRad):nominalPitchTarget;
  const desiredQ=clamp(c.pitchAttitudeGain*(pitchTarget-pitch)`);
  replace('  if(groundFeedback){\n    const trim=', `  if(c.pitchHandoffMode==='full-nose-up'&&phase==='rotate')requested.elevatorDeg=ACTUATOR_LIMITS.elevatorDeg.min;
  if(handoff&&handoffBlend<1)requested.elevatorDeg=handoff.elevatorDeg+handoffBlend*
    (clamp(requested.elevatorDeg,ACTUATOR_LIMITS.elevatorDeg.min,ACTUATOR_LIMITS.elevatorDeg.max)-handoff.elevatorDeg);
  if(c.pitchHandoffMode==='bounded-ramp'&&phase==='rotate'){
    // Request only the next reachable increment while the nose rises.
    const increment=ACTUATOR_LIMITS.elevatorDeg.rate*c.periodS;
    requested.elevatorDeg=Math.max(${experiment.rampFloorDeg},actuators.elevatorDeg-increment);
  }
  if(groundFeedback){
    const trim=`);
  replace('return {requested,commandPhase:phase,betaFeedbackRadS2,pitchTargetDeg:',
    'return {requested,commandPhase:phase,betaFeedbackRadS2,handoffBlend,pitchTargetDeg:');
  replace('let rotation=null,liftoff=null,','let rotation=null,handoff=null,liftoff=null,');
  replace("airspeedMs:before.speed};}", "airspeedMs:before.speed};\n        handoff={timeS:s.timeS,pitchRad:before.euler[1],elevatorDeg:actuators.elevatorDeg};}");
  replace("command=commandForEnvironment(model,s,actuators,phase,null,environment);",
    "command=commandForEnvironment(model,s,actuators,phase,null,environment,handoff);");
  writeFileSync(file,js);
}

async function runReplay({runtime,files,baseline}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion,bodyToWorld},{calibratedAirLoads},{propulsionLoads},{wheelContactLoads}] = await Promise.all([
      'trainer-3d','calibrated-ground','calm-takeoff','flight-actuators','rigid-body','calibrated-air','trainer-propulsion','wheel-contact'].map(fly));
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const {mode,step,schedule}=baseline;
  const gear=bench.gearProfile.gear, spanM=trainer.data.model.spanM;
  const weightN=bench.body.massKg*bench.gravityMs2, zero=baseline.rotation.timeS;
  const baseOptions={powerLimitW:350,lateThrottle:schedule,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode}};
  return experiment.policies.map(policy=>{
    const model=createCalmTakeoff(bench,{...baseOptions,pitchHandoffMode:policy});
    const {environment,propulsion,controller}=model;
    assert.equal(controller.rotationSpeedMs,11);
    const run=runCalmTakeoff(model,{maxSubstepS:step,stopAfter:'rotation',maxTimeS:Math.round((zero+experiment.observationS)*100)/100});
    assert.ok(run.rotation);
    assert.ok(Math.abs(run.rotation.timeS-zero)<1e-9);
    assert.ok(Math.abs(run.rotation.airspeedMs-baseline.rotation.airspeedMs)<1e-9);
    const entry=run.trace.find(row=>Math.abs(row.timeS-zero)<1e-9);
    const initial=sample(entry.state,entry.actuators);
    assert.ok(Math.abs(initial.motorPowerW-baseline.entryPowerW)<1e-9);
    assert.ok(Math.abs(initial.pitchDeg-baseline.frames[0].pitchDeg)<1e-9);
    for(let i=1;i<run.trace.length;i++){
      const row=run.trace[i],prior=run.trace[i-1],command=row.command;
      for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
        assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
        assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
      }
      if(command.commandPhase!=='accelerate'){
        assert.equal(command.requested.throttle,command.commandPhase==='rotate'?controller.rotationThrottle:controller.airborneThrottle);
        const [u,v,w]=airRelativeVelocityBody(prior.state,environment.windWorldMs);
        const expected=feedback.gainPerS2*Math.atan2(v,Math.hypot(u,w));
        assert.ok(Math.abs(command.betaFeedbackRadS2-Math.max(-.35,Math.min(.35,expected)))<1e-12);
      }
      if(policy==='bounded-ramp'&&command.commandPhase==='rotate'){
        const expected=Math.max(experiment.rampFloorDeg,prior.actuators.elevatorDeg-ACTUATOR_LIMITS.elevatorDeg.rate*controller.periodS);
        assert.equal(command.requested.elevatorDeg,expected);
      }
    }
    const frames=run.trace.filter(row=>row.timeS>=zero-1e-9).map(row=>sample(row.state,row.actuators,row.command));
    const firstCommand=frames.find(row=>row.commandPhase==='rotate');
    assert.ok(firstCommand);
    if(policy==='smooth'){
      assert.equal(firstCommand.handoffBlend,0);
      assert.equal(firstCommand.requestedElevatorDeg,initial.elevatorDeg);
      assert.ok(Math.abs(firstCommand.pitchTargetDeg-initial.pitchDeg)<1e-9);
    }
    const lastMainUnload=run.events.find(e=>e.type==='unload'&&e.timeBracketS[1]>=zero&&
      e.wheel.startsWith('main')&&wheelContactLoads(gear,e.state).contacts.filter(w=>w.id.startsWith('main')).every(w=>!w.loaded));
    const mainUnloaded=lastMainUnload?{bracketS:lastMainUnload.timeBracketS,...pose(lastMainUnload.state)}:null;
    const mainLoaded=frames.filter(row=>row.wheels.some(w=>w.id.startsWith('main')&&w.normalN>0));
    const allWheelClear=frames.find(row=>row.wheels.every(w=>w.normalN===0&&w.gapM>0))??null;
    const stop=sample(run.state,run.actuators);
    const rejected=run.rejectedAirStage?{...pose(run.rejectedAirStage.state),reason:run.rejectedAirStage.reason}:null;
    const result={mode,step,schedule,policy,initial,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
      reason:run.reason,firstCommand,mainUnloaded,allWheelClear,stop,rejected,
      peakPitchWhileMainLoadedDeg:mainLoaded.length?Math.max(...mainLoaded.map(f=>f.pitchDeg)):null,
      peakAbsBetaDeg:Math.max(...frames.map(f=>Math.abs(f.betaDeg))),
      peakAbsRHat:Math.max(...frames.map(f=>Math.abs(f.rHat))),frames};
    console.log(JSON.stringify({mode,step,schedule,policy,reason:run.reason,entryPitch:initial.pitchDeg,
      entryLoads:initial.wheels.map(w=>w.normalN),mainUnloaded:mainUnloaded?.afterRotationS,
      pitchAtMainUnload:mainUnloaded?.pitchDeg,pitchWhileMainLoaded:result.peakPitchWhileMainLoadedDeg,
      clearAt:allWheelClear?.afterRotationS,rotationEstablished:run.rotationEstablished?.pitchDeg}));
    return result;

    function pose(state){
      const q=state.orientationBodyToWorld;
      const [u,v,w]=airRelativeVelocityBody(state,environment.windWorldMs);
      const speedMs=Math.hypot(u,v,w);
      return {afterRotationS:state.timeS-zero,speedMs,pitchDeg:eulerFromQuaternion(q)[1]*degrees,
        pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,verticalSpeedUpMs:-state.velocityWorldMs[2],
        betaDeg:Math.atan2(v,Math.hypot(u,w))*degrees,rHat:state.angularVelocityBodyRadS[2]*spanM/(2*speedMs)};
    }
    function sample(state,controls,command=null){
      const prop=propulsionLoads(propulsion,state,environment,controls.throttle);
      const air=calibratedAirLoads(bench.air,state,environment,controls);
      const up=force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
      return {...pose(state),elevatorDeg:controls.elevatorDeg,requestedElevatorDeg:command?.requested.elevatorDeg??null,
        pitchTargetDeg:command?.pitchTargetDeg??null,commandPhase:command?.commandPhase??null,
        handoffBlend:command?.handoffBlend??null,betaFeedbackRadS2:command?.betaFeedbackRadS2??null,motorPowerW:prop.electricalPowerW,
        netUpWithoutWheelsN:up(air.forceBodyN)+up(prop.forceBodyN)-weightN,
        wheels:wheelContactLoads(gear,state).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
    }
  });
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-rotation-pitch-handoff.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=readRepo(referencePath),throttle=readRepo(throttlePath);
  for(const [file,digest] of Object.entries({...reference.sourceSha256,...throttle.sourceSha256})){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale sideslip evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  assert.deepEqual(feedback,{gainPerS2:reference.feedback.gainPerS2,maxYawAccelerationRadS2:reference.feedback.maxYawAccelerationRadS2});
  const {files}=trainerResearchInputs(directory);
  const groups=await withTrainerRuntime('trainer-rotation-pitch-handoff-',patches,async runtime=>{
    stagePitchHandoff(runtime,throttle.settings);
    const required=reference.runs.map(({mode,step,schedule,rotation,entryPowerW,frames})=>
      ({mode,step,schedule,rotation,entryPowerW,frames:frames.slice(0,1)}));
    return Promise.all(required.map(baseline=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,baseline}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>code!==0&&reject(new Error('Pitch-handoff worker exited '+code)));
    })));
  });
  const runs=groups.flat();
  assert.equal(runs.length,8*experiment.policies.length);
  const kind=r=>r.reason?.split(' ')[0]??'passed';
  const comparison=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs&&r.policy===a.policy);
    assert.ok(b);
    return {mode:a.mode,schedule:a.schedule,policy:a.policy,
      outcomeAgrees:kind(a)===kind(b)&&!!a.rotationEstablished===!!b.rotationEstablished,
      mainUnloadTimeDeltaS:a.mainUnloaded&&b.mainUnloaded?Math.abs(a.mainUnloaded.afterRotationS-b.mainUnloaded.afterRotationS):null};
  });
  const sources=[referencePath,throttlePath,'scripts/verify-trainer-rotation-pitch-handoff.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(file=>'simulation/'+file),...['calm-takeoff','wheel-contact','rigid-body',
      'calibrated-air','calibrated-ground','trainer-3d','trainer-propulsion','trainer-fin-swirl-transport','flight-actuators']
      .map(name=>'simulation/runtime/'+name+'.js')];
  const evidence={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,trainerValidated:false,problem4Closed:false,feedback,experiment,
    runs,comparison,sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
