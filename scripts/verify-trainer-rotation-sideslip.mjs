import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const handoffPath = 'docs/trainer-rotation-throttle-rudder-audit.json';
const throttlePath = 'docs/trainer-late-throttle-earlier-verification.json';
const inputs = {
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const readRepo = file=>read(path.join(repo,file));
const degrees = 180/Math.PI;
const feedback = {gainPerS2:12,maxYawAccelerationRadS2:.35,observationS:5};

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

async function runReplay({runtime,files,baseline}) {
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion},{propulsionLoads},{wheelContactLoads}] = await Promise.all([
      'trainer-3d','calibrated-ground','calm-takeoff','flight-actuators','rigid-body','trainer-propulsion','wheel-contact'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const {mode,step,schedule,normal:reference}=baseline;
  const model=createCalmTakeoff(bench,{powerLimitW:350,lateThrottle:schedule,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode}});
  const {environment,propulsion,controller}=model;
  const gear=bench.gearProfile.gear, spanM=bench.air.trainer.data.model.spanM;
  const zero=reference.rotation.timeS;
  assert.equal(controller.rotationSpeedMs,11);
  assert.equal(controller.holdRotationPower,false);
  const run=runCalmTakeoff(model,{maxSubstepS:step,stopAfter:'rotation',
    maxTimeS:Math.round((zero+feedback.observationS)*100)/100});
  assert.ok(run.rotation&&run.rotation.airspeedMs>=11);
  assert.ok(Math.abs(run.rotation.timeS-zero)<1e-9);
  assert.ok(Math.abs(run.rotation.airspeedMs-reference.rotation.airspeedMs)<1e-9);
  const launch=run.trace.find(r=>Math.abs(r.timeS-zero)<1e-9);
  const entryPowerW=propulsionLoads(propulsion,launch.state,environment,launch.actuators.throttle).electricalPowerW;
  assert.ok(Math.abs(entryPowerW-reference.entryPowerW)<1e-9);
  for(let i=1;i<run.trace.length;i++){
    const row=run.trace[i],prev=run.trace[i-1],command=row.command;
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prev.actuators[key])<=limit.rate*(row.timeS-prev.timeS)+1e-8);
    }
    if(command.commandPhase==='accelerate')assert.equal(command.betaFeedbackRadS2,0);
    else assert.equal(command.requested.throttle,command.commandPhase==='rotate'?controller.rotationThrottle:controller.airborneThrottle);
  }
  const frames=run.trace.filter(r=>r.timeS>=zero-1e-9).map(row=>sample(row.state,row.actuators,row.command));
  const stop=sample(run.state,run.actuators);
  const rejected=run.rejectedAirStage?{...kinematics(run.rejectedAirStage.state),reason:run.rejectedAirStage.reason,
    phase:run.rejectedAirStage.phase,actual:run.rejectedAirStage.actuators}:null;
  const controlPeaks={peakAbsRudderDeg:Math.max(...frames.map(f=>Math.abs(f.rudderDeg))),
    peakAbsRudderRequestDeg:Math.max(...frames.map(f=>Math.abs(f.requestedRudderDeg??0))),
    peakAbsCorrectionRadS2:Math.max(...frames.map(f=>Math.abs(f.betaFeedbackRadS2??0)))};
  const summary=xs=>({peakAbsBetaDeg:Math.max(...xs.map(f=>Math.abs(f.betaDeg))),
    peakAbsRHat:Math.max(...xs.map(f=>Math.abs(f.rHat)))});
  const oldWindow=reference.rejected?.afterRotationS??reference.stop.afterRotationS;
  const commonWindow=frames.filter(f=>f.afterRotationS<=oldWindow+1e-9);
  const result={mode,step,schedule,entryPowerW,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
    allWheelsClear:run.liftoff,reason:run.reason,stop,rejected,reachedPreviousLimitTime:stop.afterRotationS>oldWindow,
    atPreviousLimitTime:commonWindow.at(-1),commonWindow:{
      endS:commonWindow.at(-1).afterRotationS,baseline:summary(reference.frames.filter(f=>f.afterRotationS>=-1e-9&&f.afterRotationS<=commonWindow.at(-1).afterRotationS+1e-9)),
      feedback:summary(commonWindow)},peaks:{...summary(frames),...controlPeaks},frames};
  console.log(JSON.stringify({mode,step,schedule,reason:result.reason,elapsedS:stop.afterRotationS,pitch:stop.pitchDeg,
    beta:stop.betaDeg,yaw:stop.yawRateDegS,peakBeta:result.peaks.peakAbsBetaDeg,peakRudder:result.peaks.peakAbsRudderDeg,
    rotationEstablished:!!result.rotationEstablished}));
  return result;

  function kinematics(state){
    const [u,v,w]=airRelativeVelocityBody(state,environment.windWorldMs), speedMs=Math.hypot(u,v,w);
    const [bank,pitch,heading]=eulerFromQuaternion(state.orientationBodyToWorld), yaw=state.angularVelocityBodyRadS[2];
    return {timeS:state.timeS,afterRotationS:state.timeS-zero,speedMs,pitchDeg:pitch*degrees,bankDeg:bank*degrees,
      headingDeg:heading*degrees,trackDeg:Math.atan2(state.velocityWorldMs[1],state.velocityWorldMs[0])*degrees,
      betaDeg:Math.atan2(v,Math.hypot(u,w))*degrees,rHat:yaw*spanM/(2*speedMs),yawRateDegS:yaw*degrees};
  }
  function sample(state,controls,command=null){
    const prop=propulsionLoads(propulsion,state,environment,controls.throttle);
    const wheels=wheelContactLoads(gear,state);
    return {...kinematics(state),commandPhase:command?.commandPhase??null,motorPowerW:prop.electricalPowerW,
      rudderDeg:controls.rudderDeg,requestedRudderDeg:command?.requested.rudderDeg??null,
      betaFeedbackRadS2:command?.betaFeedbackRadS2??null,wheels:wheels.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-rotation-sideslip-feedback.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const audit=readRepo(handoffPath), throttle=readRepo(throttlePath);
  for(const [file,digest] of Object.entries({...audit.sourceSha256,...throttle.sourceSha256})){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale rotation evidence: '+file);
  }
  assert.equal(audit.powerLimitW,350);
  assert.equal(audit.rotationTriggerMs,11);
  assert.equal(audit.problem4Closed,false);
  const {files}=trainerResearchInputs(directory);
  const runs=await withTrainerRuntime('trainer-sideslip-feedback-',patches,async runtime=>{
    stageSideslip(runtime,throttle.settings);
    return Promise.all(audit.pairs.map(({mode,step,schedule,normal})=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,baseline:{mode,step,schedule,normal}}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>code!==0&&reject(new Error('Sideslip replay worker exited '+code)));
    })));
  });
  assert.equal(runs.length,8);
  const kind=r=>r.reason?.split(' ')[0]??'passed';
  const comparison=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    return {schedule:a.schedule,mode:a.mode,outcomeAgrees:kind(a)===kind(b)&&!!a.rotationEstablished===!!b.rotationEstablished,
      stopTimeDeltaS:Math.abs(a.stop.afterRotationS-b.stop.afterRotationS),
      peakSideslipDeltaDeg:Math.abs(a.peaks.peakAbsBetaDeg-b.peaks.peakAbsBetaDeg)};
  });
  const sources=[handoffPath,throttlePath,'scripts/verify-trainer-rotation-sideslip.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(file=>'simulation/'+file),...['calm-takeoff','wheel-contact','rigid-body',
      'calibrated-air','calibrated-ground','trainer-3d','trainer-propulsion','trainer-fin-swirl-transport','flight-actuators']
      .map(name=>'simulation/runtime/'+name+'.js')];
  const evidence={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,trainerValidated:false,problem4Closed:false,feedback,
    runs,comparison,sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
