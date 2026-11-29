import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath = 'docs/trainer-ground-pitch-load-verification.json';
const inputs = {
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const schedules = [{startMs:8,powerFraction:.75},{startMs:8,powerFraction:.45},{startMs:7,powerFraction:.45}];
const readRepo = file=>read(path.join(repo,file));
const degrees = 180/Math.PI;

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

async function runCase({runtime,files,id,powerLimitW,reference,settings,trials}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion,bodyToWorld},{calibratedAirLoads},{propulsionLoads},{wheelContactLoads}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','flight-actuators','rigid-body',
      'calibrated-air','trainer-propulsion','wheel-contact'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const options = {powerLimitW,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)}};
  const wake = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,tailSwirl:true};
  const weightN = bench.body.massKg*bench.gravityMs2;
  return {integration:reference.integration,cases:reference.cases.map(({mode,runs})=>{
    const baseline = runs.find(row=>row.policy==='pitch-and-load');
    assert.ok(baseline.earlySeparation);
    if(id==='combined'&&reference.integration.maxSubstepS===.0005){
      const repeat = simulate(mode,null);
      assert.equal(repeat.reason,baseline.reason);
      assert.ok(Math.abs(repeat.stop.speedMs-baseline.stop.speedMs)<1e-9);
      assert.ok(Math.abs(repeat.stop.pitchDeg-baseline.stop.pitchDeg)<1e-9);
    }
    return {mode,baseline:{speedMs:baseline.stop.speedMs,pitchDeg:baseline.stop.pitchDeg},runs:trials.map(t=>simulate(mode,t))};
  })};

  function simulate(mode,schedule) {
    const model = createCalmTakeoff(bench,{...options,lateThrottle:schedule,
      installationOptions:{...wake,finSwirlTransport:mode}});
    const {controller,environment,propulsion} = model;
    assert.equal(controller.rotationSpeedMs,11);
    assert.deepEqual(controller.groundPitch,settings);
    const run = runCalmTakeoff(model,{maxSubstepS:reference.integration.maxSubstepS,stopAfter:'rotation'});
    const ground = run.trace.filter(row=>row.phase==='accelerate');
    const maximumThrottle = propulsion.powerLimitW/propulsion.ratedElectricalPowerW;
    for(let i=1;i<run.trace.length;i++){
      const row = run.trace[i], prior = run.trace[i-1];
      for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
        assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
        assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
      }
      if(row.phase==='accelerate'&&schedule){
        const expected = maximumThrottle*(prior.airspeedMs>=schedule.startMs?schedule.powerFraction:1);
        assert.equal(row.command.requested.throttle,expected);
      }
      if(row.phase==='rotate')assert.equal(row.command.requested.throttle,controller.rotationThrottle);
    }
    const measure = row=>sample(row.state,row.actuators);
    const earlySeparation = run.reason==='Uncommanded liftoff before rotation.';
    const stop = sample(run.state,run.actuators);
    if(earlySeparation){
      assert.equal(run.rotation,null);
      assert.ok(stop.wheels.every(w=>w.normalN===0&&w.gapM>0));
    }
    const firstUnloads = bench.gearProfile.gear.wheels.map(({id})=>{
      const e = run.events.find(item=>item.type==='unload'&&item.phase==='accelerate'&&item.wheel===id);
      return {id,unload:e?{timeBracketS:e.timeBracketS,
        speedMs:Math.hypot(...airRelativeVelocityBody(e.state,environment.windWorldMs))}:null};
    });
    const groundRoll = [7,8,9,9.5,10,10.5,11].flatMap(targetSpeedMs=>{
      const row = ground.find(r=>r.airspeedMs>=targetSpeedMs);
      return row?[{targetSpeedMs,...measure(row)}]:[];
    });
    const pitch = [...ground.filter(row=>row.airspeedMs>=8).map(row=>row.pitchDeg),...(earlySeparation?[stop.pitchDeg]:[])];
    const allWheelsLoadedToRotation = !!run.rotation&&firstUnloads.every(w=>!w.unload);
    const pitchRangeFrom8Deg = pitch.length?[Math.min(...pitch),Math.max(...pitch)]:null;
    const firstUnloadedWheel = firstUnloads.filter(w=>w.unload)
      .sort((a,b)=>a.unload.timeBracketS[1]-b.unload.timeBracketS[1])[0]??null;
    const release = earlySeparation?run.events.findLast(e=>e.type==='separation'&&e.phase==='accelerate'):null;
    if(earlySeparation)assert.ok(release);
    const result = {schedule,reason:run.reason,stop,earlySeparation,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
      allClearBeforeRotation:release?{wheel:release.wheel,timeBracketS:release.timeBracketS,
        speedMs:Math.hypot(...airRelativeVelocityBody(release.state,environment.windWorldMs))}:null,
      allWheelsLoadedToRotation,nearLevelToRotation:!!run.rotation&&pitchRangeFrom8Deg?.every(p=>Math.abs(p)<=.5),
      firstUnloads,firstUnloadedWheel,pitchRangeFrom8Deg,groundRoll,lastGround:measure(ground.at(-1))};
    console.log(JSON.stringify({id,mode,step:reference.integration.maxSubstepS,schedule,reason:run.reason,stop:stop.speedMs,
      rotation:run.rotation?.airspeedMs,pitch:pitchRangeFrom8Deg,power:result.lastGround.motorPowerW,up:stop.netUpWithoutWheelsN,
      firstUnloaded:firstUnloadedWheel?.unload.speedMs,allClearBeforeRotation:result.allClearBeforeRotation?.speedMs,
      allWheelsLoadedToRotation}));
    return result;

    function sample(state,controls){
      const q = state.orientationBodyToWorld;
      const air = calibratedAirLoads(bench.air,state,environment,controls);
      const prop = propulsionLoads(propulsion,state,environment,controls.throttle);
      const wheel = wheelContactLoads(bench.gearProfile.gear,state);
      const up = v=>-bodyToWorld(q,v)[2];
      return {timeS:state.timeS,speedMs:air.airspeedMs,pitchDeg:eulerFromQuaternion(q)[1]*degrees,
        elevatorDeg:controls.elevatorDeg,throttle:controls.throttle,motorPowerW:prop.electricalPowerW,
        thrustN:prop.thrustN,netUpWithoutWheelsN:up(air.forceBodyN)+up(prop.forceBodyN)-weightN,
        wheels:wheel.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
    }
  }
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-late-throttle-verification.json'),...overrides]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const trials = overrides.length?overrides.map(value=>{
    const [startMs,powerFraction]=value.split(':').map(Number);
    return {startMs,powerFraction};
  }):schedules;
  const reference = readRepo(referencePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256)){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale ground feedback evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.rudderEnableMs,3);
  assert.equal(reference.problem4Closed,false);
  const {settings}=reference, {files}=trainerResearchInputs(directory);
  const reasonType = r=>r.earlySeparation?'early-separation':r.reason?.split(' ')[0]??'passed';
  const cases=await withTrainerRuntime('trainer-late-throttle-',patches,async runtime=>{
    stageThrottle(runtime,settings);
    return Promise.all(reference.cases.map(async ({id,powerLimitW,steps:refs})=>{
      const steps=await Promise.all(refs.map(reference=>new Promise((resolve,reject)=>{
        const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,reference,settings,trials}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Late throttle worker exited '+code)));
      })));
      const comparison=steps[0].cases.flatMap(({mode,runs},i)=>runs.map((a,j)=>{
        const b=steps[1].cases[i].runs[j];
        return {mode,schedule:a.schedule,outcomeAgrees:reasonType(a)===reasonType(b)&&!!a.rotation===!!b.rotation&&
          !!a.rotationEstablished===!!b.rotationEstablished&&a.allWheelsLoadedToRotation===b.allWheelsLoadedToRotation,
          stopSpeedDeltaMs:Math.abs(a.stop.speedMs-b.stop.speedMs),stopPitchDeltaDeg:Math.abs(a.stop.pitchDeg-b.stop.pitchDeg)};
      }));
      return {id,powerLimitW,steps,comparison};
    }));
  });
  assert.equal(cases.flatMap(c=>c.comparison).length,6*trials.length);
  const sources = [referencePath,'scripts/verify-trainer-late-throttle.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['calm-takeoff','wheel-contact','calibrated-ground','trainer-3d',
      'calibrated-air','flight-actuators','trainer-propulsion','rigid-body','trainer-fin-swirl-transport'].map(f=>'simulation/runtime/'+f+'.js')];
  const report={schemaVersion:1,settings,trials,rotationTriggerMs:11,rudderEnableMs:3,swirlTorqueFraction:.54,
    trainerValidated:false,problem4Closed:false,cases,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runCase(workerData));
