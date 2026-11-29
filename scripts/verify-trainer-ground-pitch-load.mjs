import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath = 'docs/trainer-ground-elevator-verification.json';
const inputs = {
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const policies = ['pitch','pitch-and-load'];
const settings = {enableMs:3,loadTargetN:.25,loadGainDegPerN:2,pitchTargetLimitDeg:.5,elevatorLimitDeg:2.5};
const readRepo = file=>read(path.join(repo,file));

function stageFeedback(runtime) {
  const constants = JSON.stringify(settings);
  change('calm-takeoff.js',[
    ["'installationTable','installationOptions'].includes(key)", "'installationTable','installationOptions','groundPitchMode'].includes(key)"],
    ['installationOptions=null}=options;', `installationOptions=null,groundPitchMode='off'}=options;
  if (!['off','pitch','pitch-and-load'].includes(groundPitchMode)) throw new RangeError('Unsupported ground pitch feedback mode.');`],
    ['lateralControlEnableMs:7}', `lateralControlEnableMs:7,groundPitchMode,groundPitch:${constants}}`],
    ["  const pitchTarget=guidance?",`  const g=c.groundPitch, groundFeedback=phase==='accelerate'&&v.speed>=g.enableMs&&c.groundPitchMode!=='off';
  let loadBiasDeg=0;
  if(groundFeedback&&c.groundPitchMode==='pitch-and-load'){
    const nose=v.wheel.contacts.find(w=>w.id==='nose').normalN;
    const main=Math.min(...v.wheel.contacts.filter(w=>w.id!=='nose').map(w=>w.normalN));
    const shortage=load=>Math.max(0,g.loadTargetN-load);
    loadBiasDeg=clamp(g.loadGainDegPerN*(shortage(main)-shortage(nose)),-g.pitchTargetLimitDeg,g.pitchTargetLimitDeg);
  }
  const pitchTarget=guidance?`],
    ["phase==='accelerate'?0:phase==='rotate'?c.rotationPitchDeg*rad", "phase==='accelerate'?loadBiasDeg*rad:phase==='rotate'?c.rotationPitchDeg*rad"],
    ["if(phase!=='accelerate')target[1]-=v.wheel.momentBodyNm[1];", "if(phase!=='accelerate'||groundFeedback)target[1]-=v.wheel.momentBodyNm[1];"],
    ["  if(v.speed>=c.lateralControlEnableMs){",`  if(groundFeedback){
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
    ["    current.contacts.forEach((c,j)=>{if", `    current.contacts.forEach((c,j)=>{
      if(previous.contacts[j].loaded&&!c.loaded)events.push({wheel:c.id,type:'unload',timeBracketS:[before,s.timeS],state:s});
    });
    current.contacts.forEach((c,j)=>{if`],
  ]);

  function change(name,replacements) {
    const file = path.join(runtime,name);
    let text = readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for (const [before,after] of replacements) {
      assert.equal(text.split(before).length,2,'Feedback insertion point changed: '+before);
      text = text.replace(before,after);
    }
    writeFileSync(file,text);
  }
}

async function runCase({runtime,files,id,powerLimitW,reference}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion,bodyToWorld},{calibratedAirLoads},{propulsionLoads},{wheelContactLoads}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','flight-actuators','rigid-body',
      'calibrated-air','trainer-propulsion','wheel-contact'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const options = {powerLimitW,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)}};
  const wake = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',
    swirlTorqueFraction:.54,tailSwirl:true};
  const weightN = bench.body.massKg*bench.gravityMs2;
  const cases = reference.cases.map(({mode,trials})=>{
    const fixed = trials.find(row=>row.groundElevatorDeg===1);
    assert.ok(fixed?.earlySeparation);
    const runs = policies.map(policy=>{
      const model = createCalmTakeoff(bench,{...options,groundPitchMode:policy,
        installationOptions:{...wake,finSwirlTransport:mode}});
      const {controller,environment,propulsion} = model;
      assert.equal(controller.rotationSpeedMs,11);
      assert.equal(controller.lateralControlEnableMs,7);
      const run = runCalmTakeoff(model,{maxSubstepS:reference.integration.maxSubstepS,stopAfter:'rotation'});
      assert.ok(run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
        const value = row.actuators[key], previous = run.trace[i-1];
        return value>=limit.min&&value<=limit.max&&(!previous||
          Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
      })));
      const ground = run.trace.filter(row=>row.phase==='accelerate');
      for(let i=1;i<ground.length;i++){
        const row = ground[i], prior = ground[i-1];
        if(prior.airspeedMs<3)assert.equal(row.command.requested.elevatorDeg,0);
        else assert.ok(Math.abs(row.command.requested.elevatorDeg)<=settings.elevatorLimitDeg);
        if(prior.airspeedMs<7)assert.equal(row.command.requested.aileronDeg,0);
      }
      const earlySeparation = run.reason==='Uncommanded liftoff before rotation.';
      const stop = sample(run.state,run.actuators);
      if(earlySeparation){
        assert.equal(run.rotation,null);
        assert.ok(stop.speedMs<11&&stop.wheels.every(w=>w.normalN===0&&w.gapM>0));
      }
      const active = ground.filter(row=>row.airspeedMs>=8);
      const pitch = [...active.map(row=>row.pitchDeg),...(earlySeparation?[stop.pitchDeg]:[])];
      const firstUnloads = bench.gearProfile.gear.wheels.map(({id})=>{
        const event = run.events.find(e=>e.wheel===id&&e.type==='unload'&&e.phase==='accelerate');
        return {id,unload:event?{timeBracketS:event.timeBracketS,
          speedMs:Math.hypot(...airRelativeVelocityBody(event.state,environment.windWorldMs)),
          pitchDeg:eulerFromQuaternion(event.state.orientationBodyToWorld)[1]*180/Math.PI}:null};
      });
      const groundRoll = [3,5,8,9,9.5,10,10.5,11].flatMap(targetSpeedMs=>{
        const row = ground.find(entry=>entry.airspeedMs>=targetSpeedMs);
        return row?[{targetSpeedMs,...sample(row.state,row.actuators),requestDeg:row.command?.requested.elevatorDeg??0,
          targetPitchDeg:row.command?.pitchTargetDeg??0}]:[];
      });
      const out = {policy,reason:run.reason,earlySeparation,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
        lastGround:sample(ground.at(-1).state,ground.at(-1).actuators),stop,firstUnloads,
        allWheelsLoadedToRotation:!!run.rotation&&firstUnloads.every(w=>!w.unload),
        phaseAtStop:run.phase,pitchRangeFrom8Deg:pitch.length?[Math.min(...pitch),Math.max(...pitch)]:null,groundRoll};
      console.log(JSON.stringify({id,mode,step:reference.integration.maxSubstepS,policy,reason:out.reason,stop:stop.speedMs,
        rotation:out.rotation?.airspeedMs,pitch:out.pitchRangeFrom8Deg,load:out.firstUnloads.map(x=>x.unload?.speedMs),
        wheels:out.lastGround.wheels.map(w=>w.normalN)}));
      return out;

      function sample(state,controls) {
        const q = state.orientationBodyToWorld;
        const air = calibratedAirLoads(bench.air,state,environment,controls);
        const prop = propulsionLoads(propulsion,state,environment,controls.throttle);
        const liftUp = load=>-bodyToWorld(q,load.forceBodyN)[2];
        const w = wheelContactLoads(bench.gearProfile.gear,state);
        return {timeS:state.timeS,speedMs:air.airspeedMs,pitchDeg:eulerFromQuaternion(q)[1]*180/Math.PI,
          pitchRateDegS:state.angularVelocityBodyRadS[1]*180/Math.PI,elevatorDeg:controls.elevatorDeg,
          netUpWithoutWheelsN:liftUp(air)+liftUp(prop)-weightN,
          wheels:w.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
      }
    });
    return {mode,fixedOneDegree:{reason:fixed.outcome,speedMs:fixed.stop.speedMs,pitchRangeFrom8Deg:fixed.pitchRangeFrom8Deg},runs};
  });
  return {integration:reference.integration,cases};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-ground-pitch-load-verification.json')] = process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference = readRepo(referencePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256)){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale fixed-elevator evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.rudderEnableMs,3);
  assert.equal(reference.problem4Closed,false);
  const {files} = trainerResearchInputs(directory);
  const reasonType = run=>run.earlySeparation?'early-separation':run.reason?.split(' ')[0]??'passed';
  const cases = await withTrainerRuntime('trainer-ground-pitch-load-',patches,async runtime=>{
    stageFeedback(runtime);
    return Promise.all(reference.cases.map(async ({id,powerLimitW,steps:refs})=>{
      const steps = await Promise.all(refs.map(reference=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,reference}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Ground pitch worker exited '+code)));
      })));
      const comparison = steps[0].cases.flatMap(({mode,runs},i)=>runs.map((a,j)=>{
        const b = steps[1].cases[i].runs[j];
        return {mode,policy:a.policy,outcomeAgrees:reasonType(a)===reasonType(b)&&!!a.rotation===!!b.rotation&&
          !!a.rotationEstablished===!!b.rotationEstablished&&a.allWheelsLoadedToRotation===b.allWheelsLoadedToRotation,
          stopSpeedDeltaMs:Math.abs(a.stop.speedMs-b.stop.speedMs),stopPitchDeltaDeg:Math.abs(a.stop.pitchDeg-b.stop.pitchDeg)};
      }));
      return {id,powerLimitW,steps,comparison};
    }));
  });
  assert.equal(cases.flatMap(c=>c.comparison).length,12);
  const sources = [referencePath,'scripts/verify-trainer-ground-pitch-load.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['calm-takeoff','wheel-contact',
      'trainer-3d','calibrated-air','flight-actuators','trainer-propulsion','rigid-body','trainer-fin-swirl-transport'].map(f=>'simulation/runtime/'+f+'.js')];
  const report={schemaVersion:1,settings,rotationTriggerMs:11,rudderEnableMs:3,swirlTorqueFraction:.54,
    trainerValidated:false,problem4Closed:false,cases,sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runCase(workerData));
