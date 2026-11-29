import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath='docs/trainer-rotation-pitch-handoff.json';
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
const taper={releaseQHat:.0015,rotationTargetQHat:.0015};

// Reproduce the archived 350 W controller in a temporary research runtime.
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

// Diagnostics only. Capture the attempted state that tripped an existing guard.
function stageClimbDiagnostics(runtime){
  const file=path.join(runtime,'calm-climb.js');
  let js=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
  function replace(before,after){
    assert.equal(js.split(before).length,2,'Climb diagnostic insertion point changed: '+before);
    js=js.replace(before,after);
  }
  replace('let fullyCalibrated=true','let rejectedClimbState=null,fullyCalibrated=true');
  replace('        const air=calibratedAirLoads','        try {\n        const air=calibratedAirLoads');
  replace('      };\n      if(stabilizeClimbLimit)',
    '        }catch(error){rejectedClimbState={state:stage,actuators:achieved,reason:error.message};throw error;}\n      };\n      if(stabilizeClimbLimit)');
  replace('return {ok,reason,checkpoint:','return {ok,reason,rejectedClimbState,checkpoint:');
  writeFileSync(file,js);
}

function stagePitchRateTaper(runtime){
  const file=path.join(runtime,'calm-takeoff.js');
  let js=readFileSync(file,'utf8');
  function replace(before,after){
    assert.equal(js.split(before).length,2,'Pitch rate insertion point changed: '+before);
    js=js.replace(before,after);
  }
  replace("'holdRotationPower','pitchHandoffMode'].includes(key)",
    "'holdRotationPower','pitchHandoffMode','pitchRateTaper'].includes(key)");
  replace("pitchHandoffMode='smooth'}=options;", "pitchHandoffMode='smooth',pitchRateTaper=false}=options;");
  replace('holdRotationPower,pitchHandoffMode,','holdRotationPower,pitchHandoffMode,pitchRateTaper,');
  replace('  const desiredQ=clamp(c.pitchAttitudeGain*(pitchTarget-pitch),-c.maxPitchRateRadS,c.maxPitchRateRadS);',
    `  const rateScale=2*v.speed/model.bench.air.trainer.data.model.chordM;
  if(c.pitchRateTaper&&phase==='rotate'&&handoff&&w[1]>=rateScale*${taper.releaseQHat})handoff.releasedRamp=true;
  const pitchRateLimit=c.pitchRateTaper&&phase==='rotate'?
    Math.min(c.maxPitchRateRadS,rateScale*${taper.rotationTargetQHat}):c.maxPitchRateRadS;
  const desiredQ=clamp(c.pitchAttitudeGain*(pitchTarget-pitch),-pitchRateLimit,pitchRateLimit);`);
  replace("c.pitchHandoffMode==='bounded-ramp'&&phase==='rotate'",
    "c.pitchHandoffMode==='bounded-ramp'&&phase==='rotate'&&!handoff?.releasedRamp");
  writeFileSync(file,js);
}

async function runReplay({runtime,files,reference,pitchRateTaper}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{propulsionLoads},
    {aircraftClearance},{assessFlightSite,createFlightSite}] = await Promise.all([
    'trainer-3d','calibrated-ground','calm-climb','flight-actuators','rigid-body','wheel-contact','trainer-propulsion',
    'aircraft-clearance','flight-site'].map(fly));
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const {mode,step,schedule}=reference;
  const model=createCalmClimb(bench,{powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper,
    stabilizeClimbLimit:true,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode}});
  const {environment,propulsion,controller}=model.takeoff;
  assert.equal(controller.rotationSpeedMs,11);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS:step*5,stopAfter:'climb'});
  const {baseline,mission}=run;
  assert.deepEqual(baseline.rotation,reference.rotation);
  if(!pitchRateTaper){
    assert.deepEqual(baseline.rotationEstablished,reference.rotationEstablished);
    const rotationRow=run.trace.find(row=>row.timeS===baseline.rotationEstablished.timeS);
    assert.equal(rotationRow.actuators.elevatorDeg,reference.stop.elevatorDeg);
  }
  const separation=baseline.liftoff;
  const liftoffFrame=separation?run.trace.find(row=>row.timeS===separation.timeBracketS[1]):null;
  const recontacts=separation?baseline.events.filter(event=>event.type==='contact'&&
    event.timeBracketS[1]>separation.timeBracketS[1]):[];
  const takeoffStop=snapshot(baseline.state,baseline.actuators);
  if(baseline.ok){
    assert.ok(separation&&liftoffFrame);
    assert.equal(recontacts.length,0);
    assert.ok(takeoffStop.timeS-separation.timeBracketS[1]>=model.takeoff.mission.continuousAirborneS-1e-9);
    assert.ok(takeoffStop.cgHeightM>=model.takeoff.mission.cgHeightM);
    assert.ok(takeoffStop.wheels.every(w=>w.gapM>=model.takeoff.mission.wheelGapM));
    assert.ok(takeoffStop.climbRateMs>0);
  }
  let feedbackTicks=0,climbTicks=0,climbLimitedTicks=0;
  for(let i=1;i<run.trace.length;i++){
    const row=run.trace[i],prior=run.trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
    if(row.command?.commandPhase==='rotate'||row.command?.commandPhase==='airborne'){
      const [u,v,w]=airRelativeVelocityBody(prior.state,environment.windWorldMs);
      const expected=feedback.gainPerS2*Math.atan2(v,Math.hypot(u,w));
      assert.ok(Math.abs(row.command.betaFeedbackRadS2-Math.max(-.35,Math.min(.35,expected)))<1e-12);
      feedbackTicks++;
    }
    if(row.phase==='climb'){
      assert.equal(row.command.commandPhase,'airborne');
      climbTicks++;
      if(Object.values(row.actuatorStatus.saturated).some(Boolean))climbLimitedTicks++;
    }
  }
  const trace=run.trace.filter(row=>row.timeS>=baseline.rotation.timeS);
  const samples=trace.map(row=>snapshot(row.state,row.actuators,row.command));
  const site=assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
  const rejectedClimb=run.rejectedClimbState;
  const rejectedTakeoff=baseline.rejectedAirStage;
  const result={mode,step,airStepS:step*5,schedule,pitchRateTaper,rotation:baseline.rotation,rotationEstablished:baseline.rotationEstablished,
    separation:separation?{...separation,sample:liftoffFrame?snapshot(liftoffFrame.state,liftoffFrame.actuators,liftoffFrame.command):null}:null,
    sustainedLiftoff:baseline.ok,takeoffReason:baseline.reason,takeoffStop,recontactCount:recontacts.length,
    initialClimb:run.ok,sustainedClimb:run.sustained,reason:run.reason,terminal:snapshot(run.state,run.actuators),
    rejectedTakeoff:rejectedTakeoff?{...snapshot(rejectedTakeoff.state,rejectedTakeoff.actuators),reason:rejectedTakeoff.reason}:null,
    rejectedClimb:rejectedClimb?{...snapshot(rejectedClimb.state,rejectedClimb.actuators),reason:rejectedClimb.reason}:null,
    energyWh:run.energyWh,feedbackTicks,climbTicks,climbLimitedTicks,siteStatus:site.status,siteFailure:site.failure,
    throughClimbLimits:mission,takeoffLimits:model.takeoff.mission,samples};
  console.log(JSON.stringify({mode,step,schedule,pitchRateTaper,triggerS:baseline.rotation.timeS,
    establishedS:baseline.rotationEstablished?.timeS,separationS:separation?.timeBracketS[1],
    sustainedLiftoff:baseline.ok,initialClimb:run.ok,reason:run.reason,takeoffS:takeoffStop.timeS,takeoffX:takeoffStop.distanceM,
    takeoffY:takeoffStop.crossTrackM,takeoffHeading:takeoffStop.headingDeg,climbTicks,siteFailure:site.failure}));
  return result;

  function snapshot(state,controls,command=null){
    const [u,v,w]=airRelativeVelocityBody(state,environment.windWorldMs);
    const [bankDeg,pitchDeg,headingDeg]=eulerFromQuaternion(state.orientationBodyToWorld).map(a=>a*degrees);
    const [distanceM,crossTrackM,downM]=state.positionWorldM;
    const [forwardMs,sideMs,downMs]=state.velocityWorldMs;
    const speedMs=Math.hypot(u,v,w);
    return {timeS:state.timeS,distanceM,crossTrackM,cgHeightM:-downM,
      lowestPointM:aircraftClearance(model.envelope,state,0).minimumHeightM,
      speedMs,bankDeg,pitchDeg,headingDeg,betaDeg:Math.atan2(v,Math.hypot(u,w))*degrees,
      qHat:state.angularVelocityBodyRadS[1]*trainer.data.model.chordM/(2*speedMs),
      pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,
      rHat:state.angularVelocityBodyRadS[2]*trainer.data.model.spanM/(2*speedMs),
      flightPathDeg:Math.atan2(-downMs,Math.hypot(forwardMs,sideMs))*degrees,climbRateMs:-downMs,
      controls:controls??null,commandPhase:command?.commandPhase??null,betaFeedbackRadS2:command?.betaFeedbackRadS2??null,
      motorPowerW:controls?propulsionLoads(propulsion,state,environment,controls.throttle).electricalPowerW:null,
      wheels:wheelContactLoads(bench.gearProfile.gear,state).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-350w-initial-climb-verification.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=readRepo(referencePath),throttle=readRepo(throttlePath);
  for(const [file,digest] of Object.entries({...reference.sourceSha256,...throttle.sourceSha256})){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale rotation evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  assert.deepEqual(feedback,reference.feedback);
  assert.deepEqual(experiment,reference.experiment);
  const {files}=trainerResearchInputs(directory);
  const required=reference.runs.filter(row=>row.policy==='bounded-ramp');
  assert.equal(required.length,8);
  const runs=await withTrainerRuntime('trainer-350w-initial-climb-',patches,async runtime=>{
    stagePitchHandoff(runtime,throttle.settings);
    stagePitchRateTaper(runtime);
    stageClimbDiagnostics(runtime);
    const group=pitchRateTaper=>Promise.all(required.map(({mode,step,schedule,rotation,rotationEstablished,stop})=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,pitchRateTaper,
        reference:{mode,step,schedule,rotation,rotationEstablished,stop}}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>code!==0&&reject(new Error('Initial-climb worker exited '+code)));
    })));
    return [...await group(true),...await group(false)];
  });
  const failureType=run=>run.reason?.match(/^(alphaDeg|betaDeg|pHat|qHat|rHat) /)?.[1]??run.reason;
  const comparison=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs&&r.pitchRateTaper===a.pitchRateTaper);
    assert.ok(b);
    return {mode:a.mode,schedule:a.schedule,pitchRateTaper:a.pitchRateTaper,
      outcomeAgrees:!!a.separation===!!b.separation&&a.sustainedLiftoff===b.sustainedLiftoff&&a.initialClimb===b.initialClimb,
      failureTypeAgrees:failureType(a)===failureType(b),
      separationTimeDeltaS:a.separation&&b.separation?Math.abs(a.separation.timeBracketS[1]-b.separation.timeBracketS[1]):null,
      takeoffStopDistanceDeltaM:Math.abs(a.takeoffStop.distanceM-b.takeoffStop.distanceM),
      terminalDistanceDeltaM:Math.abs(a.terminal.distanceM-b.terminal.distanceM)};
  });
  const sources=[...Object.keys(reference.sourceSha256),referencePath,'scripts/verify-trainer-350w-initial-climb.mjs',
    ...['calm-climb','aircraft-clearance','flight-site','path-guidance','lateral-allocation','wind-compensation']
      .map(name=>'simulation/runtime/'+name+'.js')];
  const evidence={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,trainerValidated:false,problem4Closed:false,
    policy:'bounded-ramp',feedback,taper,runs,comparison,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
