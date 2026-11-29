import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath = 'docs/trainer-late-throttle-earlier-verification.json';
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
const degrees=180/Math.PI;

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

async function runCase({runtime,files,reference,step,settings,mode,archived,hold}) {
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion,worldToBody},{calibratedAirLoads},{propulsionLoads},{wheelContactLoads},{cross}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','flight-actuators','rigid-body','calibrated-air',
      'trainer-propulsion','wheel-contact','ground-math'].map(fly));
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const powerLimitW=reference.powerLimitW;
  const schedule=archived.schedule;
  const options={powerLimitW,lateThrottle:schedule,holdRotationPower:hold,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)}};
  const installation={tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54};
  const model=createCalmTakeoff(bench,{...options,installationOptions:{...installation,tailSwirl:true,finSwirlTransport:mode}});
  const horizontal=createCalmTakeoff(bench,{...options,installationOptions:{...installation,tailSwirl:'horizontal-only'}});
  const {controller,environment,propulsion}=model;
  const spanM=bench.air.trainer.data.model.spanM;
  const ratedW=propulsion.ratedElectricalPowerW;
  const entryPowerW=archived.lastGround.motorPowerW;
  const gear=bench.gearProfile.gear;
  assert.equal(controller.rotationSpeedMs,11);
  assert.equal(controller.rotationThrottle,.45);
  assert.deepEqual(controller.groundPitch,settings);
  const horizonS=Math.ceil((archived.stop.timeS+.04)*100)/100;
  const run=runCalmTakeoff(model,{maxSubstepS:step,stopAfter:'rotation',maxTimeS:horizonS});
  assert.ok(run.rotation&&run.rotation.airspeedMs>=11);
  assert.ok(Math.abs(run.rotation.airspeedMs-archived.rotation.airspeedMs)<1e-9);
  if(!hold){
    assert.equal(run.reason,archived.reason);
    assert.ok(run.rejectedAirStage);
    assert.equal(run.rejectedAirStage.reason,run.reason);
  }
  assert.ok(run.trace.every((r,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
    const u=r.actuators[key], p=run.trace[i-1];
    return u>=limit.min&&u<=limit.max&&(!p||Math.abs(u-p.actuators[key])<=limit.rate*(r.timeS-p.timeS)+1e-8);
  })));
  const tau=run.rotation.timeS;
  const frames=run.trace.filter(r=>r.timeS>=tau-.051).map(row=>
    frame(row.state,row.actuators,row.command?.requested??null,row.phase,row.command?.commandPhase??null));
  const stop=frame(run.state,run.actuators,null,run.phase);
  if(!hold){
    assert.ok(Math.abs(stop.speedMs-archived.stop.speedMs)<1e-9);
    assert.ok(Math.abs(stop.motorPowerW-archived.stop.motorPowerW)<1e-9);
  }
  const rejected=run.rejectedAirStage?{
    ...kinematics(run.rejectedAirStage.state),phase:run.rejectedAirStage.phase,requested:run.rejectedAirStage.requested,
    actual:run.rejectedAirStage.actuators,motorPowerW:Math.min(powerLimitW,ratedW*run.rejectedAirStage.actuators.throttle),
    reason:run.rejectedAirStage.reason}:null;
  const rotationFrames=frames.filter(r=>r.commandPhase==='rotate');
  const airborneFrames=frames.filter(r=>r.commandPhase==='airborne');
  assert.ok(rotationFrames.length>0&&rotationFrames.every(r=>
    Math.abs(r.requestedMotorW-(hold?entryPowerW:ratedW*controller.rotationThrottle))<1e-9));
  assert.ok(airborneFrames.every(r=>Math.abs(r.requestedMotorW-(hold?entryPowerW:ratedW*controller.airborneThrottle))<1e-9));
  const firstRotation=rotationFrames[0];
  const result={schedule,mode,hold,step,horizonS,entryPowerW,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
    reason:run.reason,stop,rejected,firstRotation,firstAirborneCommand:airborneFrames[0]??null,
    firstWheelSeparation:run.liftoff,frames};
  console.log(JSON.stringify({mode,step,schedule,hold,rot:tau,stop:stop.timeS,reason:run.reason,
    power:stop.motorPowerW,rudder:stop.actual.rudderDeg,request:firstRotation.requested.rudderDeg,beta:stop.betaDeg,yaw:stop.yawRateDegS}));
  return result;

  function kinematics(state){
    const [u,v,w]=airRelativeVelocityBody(state,environment.windWorldMs);
    const speedMs=Math.hypot(u,v,w), yaw=state.angularVelocityBodyRadS[2];
    const [bank,pitch,heading]=eulerFromQuaternion(state.orientationBodyToWorld);
    return {timeS:state.timeS,afterRotationS:state.timeS-tau,speedMs,headingDeg:heading*degrees,bankDeg:bank*degrees,pitchDeg:pitch*degrees,
      groundTrackDeg:Math.atan2(state.velocityWorldMs[1],state.velocityWorldMs[0])*degrees,
      betaDeg:Math.atan2(v,Math.hypot(u,w))*degrees,rHat:yaw*spanM/(2*speedMs),yawRateDegS:yaw*degrees,
      yawRateLimitDegS:.02*speedMs/spanM*degrees};
  }

  function frame(state,actual,requested,phase,commandPhase=null){
    const wh=wheelContactLoads(gear,state);
    const prop=propulsionLoads(propulsion,state,environment,actual.throttle);
    const aero=(controls=actual,env=environment)=>calibratedAirLoads(bench.air,state,env,controls).momentBodyNm[2];
    const actualAirYaw=aero(), rudderOff={...actual,rudderDeg:0}, centeredYaw=aero(rudderOff);
    const airWithoutFin=aero(rudderOff,horizontal.environment);
    const finYawNm=centeredYaw-airWithoutFin, rudderYawNm=actualAirYaw-centeredYaw;
    const wheels=wh.contacts.map((w,i)=>({id:w.id,normalN:w.normalN,sideSlipMs:w.lateralVelocityMs,
      yawNm:cross(gear.wheels[i].offsetBodyM,worldToBody(state.orientationBodyToWorld,w.forceWorldN))[2]}));
    assert.ok(Math.abs(wheels.reduce((sum,w)=>sum+w.yawNm,0)-wh.momentBodyNm[2])<1e-9);
    const heldThrottle={...actual,throttle:entryPowerW/ratedW};
    return {...kinematics(state),phase,commandPhase,requested,actual,motorPowerW:prop.electricalPowerW,
      requestedMotorW:requested?Math.min(powerLimitW,requested.throttle*ratedW):null,wheels,
      yaw:{finWithRudderCenteredNm:finYawNm,rudderIncrementNm:rudderYawNm,otherAirWithRudderCenteredNm:airWithoutFin,
        wheelNm:wh.momentBodyNm[2],propNm:prop.momentBodyNm[2],
        netNm:actualAirYaw+wh.momentBodyNm[2]+prop.momentBodyNm[2],
        powerRampAirIncrementNm:actualAirYaw-aero(heldThrottle)}};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-rotation-throttle-rudder-audit.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const old=readRepo(referencePath);
  for(const [file,digest] of Object.entries(old.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,'Stale throttle evidence: '+file);
  assert.equal(old.rotationTriggerMs,11);
  assert.equal(old.problem4Closed,false);
  const reference=old.cases.find(c=>c.id==='combined-350w');
  assert.equal(reference.powerLimitW,350);
  const {files}=trainerResearchInputs(directory), {settings}=old;
  const pairs=await withTrainerRuntime('trainer-rotation-response-',patches,async runtime=>{
    stageRotationAudit(runtime,settings);
    // One worker per case/step. Replay the original handoff before the held-power test.
    return Promise.all(reference.steps.flatMap(step=>step.cases.flatMap(({mode,runs})=>runs.map(async archived=>{
      const results=await new Promise((resolve,reject)=>{
        const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,reference:{powerLimitW:reference.powerLimitW},
          step:step.integration.maxSubstepS,settings,mode,archived}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Rotation audit worker exited '+code)));
      });
      return {mode,step:step.integration.maxSubstepS,schedule:archived.schedule,...results};
    }))));
  });
  assert.equal(pairs.length,8);
  const sources=[referencePath,'scripts/audit-trainer-rotation-throttle-rudder.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['calm-takeoff','wheel-contact','calibrated-ground',
      'trainer-3d','calibrated-air','flight-actuators','trainer-propulsion','rigid-body','trainer-fin-swirl-transport','ground-math']
      .map(f=>'simulation/runtime/'+f+'.js')];
  writeFileSync(output,JSON.stringify({schemaVersion:1,caseId:reference.id,powerLimitW:350,rotationTriggerMs:11,
    problem4Closed:false,trainerValidated:false,pairs,sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))},null,2)+'\n');
}

if(isMainThread)await main();
else {
  const normal=await runCase({...workerData,hold:false});
  const held=await runCase({...workerData,hold:true});
  parentPort.postMessage({normal,held});
}
