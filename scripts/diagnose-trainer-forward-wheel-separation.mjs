import assert from 'node:assert/strict';
import {copyFileSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageBenchPower} from './stage-trainer-bench-power.mjs';

const priorPath='docs/trainer-350w-bench-power-replays.json';
const forwardPath='docs/trainer-350w-forward-propeller-replays.json';
const centerlinePath='docs/trainer-350w-centerline-verification.json';
const modelPath='simulation/trainer-forward-propeller.mjs';
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];
const speeds=[9.5,10,10.5,10.75,10.9];
const variants={original:[false,false],refined:[true,true],thrustOnly:[true,false],washOnly:[false,true]};
const degrees=180/Math.PI;

function stage(runtime){
  stageBenchPower(runtime);
  copyFileSync(path.join(repo,modelPath),path.join(runtime,'trainer-forward-propeller.js'));
  edit('trainer-propulsion.js',[
    ["import {airRelativeVelocityBody}","import {forwardPropellerPoint} from './trainer-forward-propeller.js';\nimport {airRelativeVelocityBody}"],
    ['  const battery=model.pack?',`  const nominalShaftPowerW=electricalPowerW*model.motorEfficiency;
  const forward=model.benchPower?.forward?forwardPropellerPoint(model.benchPower.forward,axial,nominalShaftPowerW,rho,model.diameterM):null;
  if(forward){
    rpm+=forward.weight*(forward.rpm-rpm);
    thrust+=forward.weight*(forward.thrustN-thrust);
    shaftPowerW+=forward.weight*(nominalShaftPowerW-shaftPowerW);
    diskPowerW=thrust*(axial+induced(thrust));
    if(diskPowerW>shaftPowerW)throw new RangeError('Forward propeller momentum power exceeds shaft power.');
  }
  const battery=model.pack?`],
    ['return {benchWeight:','return {forwardWeight:forward?.weight??0,benchWeight:'],
  ]);
  edit('calm-takeoff.js',[
    ['  const installation=installationOptions?createTrainerInstallation(bench.air.trainer.data.model,installationTable,propulsion,installationOptions):null;',
      `  const installedPropeller=benchPower?.washMatch===false
    ?createTrainerPropulsion(bench.air.trainer,{powerLimitW,benchPower:{...benchPower,forward:benchPower.washForward}})
    :propulsion;
  const installation=installationOptions?createTrainerInstallation(bench.air.trainer.data.model,installationTable,installedPropeller,installationOptions):null;`],
    ["!['acceleration','rotation','liftoff'].includes(stopAfter)", "!['acceleration','rotation','liftoff','first-separation'].includes(stopAfter)"],
    ['events.push(...result.events.map(event=>({...event,phase})));',
      'events.push(...result.events.map(event=>({...event,phase,startTime,initialActuators,requested:command.requested})));'],
    ['      record(command,ramp);',"      record(command,ramp);\n      if(stopAfter==='first-separation'&&liftoff){completed=true;break;}"],
  ]);
  edit('wheel-contact.js',[
    ['    const before=s.timeS;', '    const before=s.timeS,beforeState=s;'],
    ["type:'unload',timeBracketS:[before,s.timeS],state:s", "type:'unload',timeBracketS:[before,s.timeS],state:s,beforeState"],
    ["type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS],state:s",
      "type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS],state:s,beforeState"],
  ]);
  edit('trainer-installation.js',[
    ['  let force = [...base.forceBodyN], moment = [...base.momentBodyNm];',
      `  let force = [...base.forceBodyN], moment = [...base.momentBodyNm];
  if(environment.auditPropwash)diagnostics.bySurface={};`],
    ['        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);',
      `        if(environment.auditPropwash){
          const detail=diagnostics.bySurface[name]??={forceBodyN:[0,0,0],pitchNm:0};
          const delta=after.map((value,i)=>value-before[i]);
          detail.forceBodyN=add(detail.forceBodyN,delta);
          detail.pitchNm+=cross(pointM,delta)[1];
        }
        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);`],
  ]);

  function edit(name,edits){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of edits){
      assert.equal(source.split(before).length,2,'Missing or ambiguous diagnostic anchor: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

async function diagnose({runtime,files,prior,forward,benchPower,centerlineGuidance}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{calibratedAirLoads},
    {propulsionLoads},{wheelContactLoads},{actuatorRamp},{bodyToWorld,eulerFromQuaternion},{interpolateSiteState}]
    =await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion',
      'wheel-contact','flight-actuators','rigid-body','flight-site'].map(fly));
  const {mode,step,airStepS,schedule}=prior;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const weightN=bench.body.massKg*bench.gravityMs2;
  const options={powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')}};
  const wash={tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
    swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode};
  const models=Object.fromEntries(Object.entries(variants).map(([name,[direct,installed]])=>[
    name,createCalmTakeoff(bench,{...options,installationOptions:wash,
      benchPower:{...benchPower,forward:direct?benchPower.maps:null,washMatch:direct===installed,
        washForward:installed?benchPower.maps:null}}),
  ]));
  const noWash=createCalmTakeoff(bench,{...options,benchPower,installationOptions:{tailGroundEffect:true,propwash:false}});
  const firstStates={},matches={};
  const results={mode,step,airStepS,schedule,weightN};
  for(const [name,model] of Object.entries(models)){
    assert.equal(model.controller.rotationSpeedMs,11);
    assert.equal(model.propulsion.deliveredPowerLimitW,325);
    const run=runCalmTakeoff(model,{maxSubstepS:step,maxTimeS:4.5,stopAfter:'first-separation'});
    const terminal={state:run.state,actuators:run.actuators,timeS:run.state.timeS};
    if(name==='original'){
      assert.deepEqual(run.rotation,prior.rotation);
      assert.deepEqual(run.liftoff,prior.liftoff);
    }
    if(name==='refined'){
      assert.deepEqual(run.rotation,forward.rotation);
      assert.deepEqual(run.liftoff,forward.liftoff);
      if(!forward.rotation){
        assert.equal(run.reason,forward.reason);
        assert.equal(run.state.timeS,forward.terminalTimeS);
      }
    }
    const history=[...run.trace];
    if(history.at(-1).timeS<terminal.timeS)history.push({...terminal,airspeedMs:Math.hypot(...terminal.state.velocityWorldMs)});
    matches[name]=Object.fromEntries(speeds.map(speed=>[speed,matchedState(history,speed)]));
    const terminalSample=sample(model,terminal);
    const wheels=terminalSample.wheels.map(({id})=>{
      const last=type=>run.events.findLast(event=>event.type===type&&event.wheel===id);
      return {id,unload:eventData(last('unload')),separation:eventData(last('separation'))};
    });
    const last=wheels.reduce((a,b)=>(b.separation?.bracketS[1]??-1)>(a.separation?.bracketS[1]??-1)?b:a);
    const separated=run.liftoff||run.reason==='Uncommanded liftoff before rotation.';
    if(separated){
      assert.ok(last.separation&&wheels.every(wheel=>wheel.separation));
      assert.ok(last.separation.after.wheels.every(wheel=>wheel.normalN===0&&wheel.gapM>=0));
    }
    firstStates[name]=separated?eventState(run.events.find(event=>event.type==='separation'&&event.wheel===last.id&&
      event.timeBracketS[1]===last.separation.bracketS[1]),true):null;
    results[name]={reason:run.reason,rotation:run.rotation,rotationEstablished:run.rotationEstablished,liftoff:run.liftoff,
      terminal:terminalSample,lastWheel:separated?last.id:null,lastSeparation:separated?last.separation:null,wheels,
      matched:Object.fromEntries(speeds.map(speed=>[speed,matches[name][speed]?sample(model,matches[name][speed]):null]))};

    function eventData(event){
      if(!event)return null;
      return {phase:event.phase,bracketS:event.timeBracketS,
        before:sample(model,eventState(event,false)),after:sample(model,eventState(event,true))};
    }
  }
  results.refinedPoseWithOriginalLoads=firstStates.refined?sample(models.original,firstStates.refined):null;
  results.originalPoseWithRefinedLoads=Object.fromEntries(speeds.map(speed=>[speed,
    matches.original[speed]?sample(models.refined,matches.original[speed]):null]));
  console.log(JSON.stringify({mode,step,schedule,
    variants:Object.fromEntries(Object.keys(variants).map(name=>[name,{reason:results[name].reason,
      phase:results[name].lastSeparation?.phase,speedMs:results[name].lastSeparation?.after.speedMs,
      rotationEstablished:!!results[name].rotationEstablished}]))}));
  return results;

  function eventState(event,after){
    const state=after?event.state:event.beforeState;
    return {state,actuators:actuatorRamp(event.initialActuators,event.requested,Math.max(0,state.timeS-event.startTime)).achieved};
  }

  function matchedState(history,target){
    const hi=history.findIndex(row=>row.airspeedMs>=target);
    if(hi<=0)return null;
    const a=history[hi-1],b=history[hi];
    let low=0,high=1;
    for(let i=0;i<34;i++){
      const u=(low+high)/2;
      const velocity=a.state.velocityWorldMs.map((v,j)=>v+u*(b.state.velocityWorldMs[j]-v));
      if(Math.hypot(...velocity)<target)low=u;
      else high=u;
    }
    const state=interpolateSiteState(a.state,b.state,high);
    const actuators=b.command?actuatorRamp(a.actuators,b.command.requested,state.timeS-a.timeS).achieved:
      Object.fromEntries(Object.entries(a.actuators).map(([key,value])=>[key,value+high*(b.actuators[key]-value)]));
    return {state,actuators};
  }

  function sample(model,{state,actuators}){
    const env={...model.environment,auditPropwash:true};
    const orientation=state.orientationBodyToWorld;
    const up=force=>-bodyToWorld(orientation,force)[2];
    const air=calibratedAirLoads(bench.air,state,env,actuators);
    const dry=calibratedAirLoads(bench.air,state,noWash.environment,actuators);
    const prop=propulsionLoads(model.propulsion,state,env,actuators.throttle);
    const wakeProp=propulsionLoads(model.environment.installation.propulsion,state,env,actuators.throttle);
    const contact=wheelContactLoads(bench.gearProfile.gear,state);
    const washBySurface=Object.fromEntries(Object.entries(air.installation.bySurface??{}).map(([key,value])=>
      [key,{upN:up(value.forceBodyN),pitchNm:value.pitchNm}]));
    const washUp=up(air.forceBodyN)-up(dry.forceBodyN);
    const pitch=air.momentBodyNm[1]-dry.momentBodyNm[1];
    const terms=Object.values(washBySurface);
    assert.ok(Math.abs(terms.reduce((sum,v)=>sum+v.upN,0)-washUp)<1e-9);
    assert.ok(Math.abs(terms.reduce((sum,v)=>sum+v.pitchNm,0)-pitch)<1e-9);
    assert.ok(Math.abs(prop.diskPowerResidualW)<1e-8&&prop.electricalPowerW<=325+1e-8);
    const net=up(air.forceBodyN)+up(prop.forceBodyN)-weightN;
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],speedMs:Math.hypot(...state.velocityWorldMs),
      pitchDeg:eulerFromQuaternion(orientation)[1]*degrees,pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,
      alphaDeg:air.conditions?.alphaDeg??null,upSpeedMs:-state.velocityWorldMs[2],actuators,
      thrustN:prop.thrustN,thrustUpN:up(prop.forceBodyN),rpm:prop.rpm,shaftTorqueNm:prop.shaftTorqueNm,
      motorW:prop.electricalPowerW,wakePropThrustN:wakeProp.thrustN,inducedMs:wakeProp.inducedVelocityMs,
      wakeMaxAxialMs:air.installation.propwashMaxAxialIncreaseMs,washUpN:washUp,washBySurface,
      dryAirUpN:up(dry.forceBodyN),airUpN:up(air.forceBodyN),netUpWithoutWheelsN:net,
      netUpWithoutWashOrWheelsN:net-washUp,pitchNm:{airWithoutWash:dry.momentBodyNm[1],wash:pitch,thrust:prop.momentBodyNm[1],
        wheels:contact.momentBodyNm[1]},
      wheels:contact.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-350w-forward-wheel-separation.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const prior=readRepo(priorPath),forward=readRepo(forwardPath),centerline=readRepo(centerlinePath);
  const installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json');
  const rotationTriggerMs=11,clearanceDistanceToleranceM=.05;
  for(const report of [prior,forward]){
    assert.equal(report.rotationTriggerMs,rotationTriggerMs);
    assert.equal(report.clearanceDistanceToleranceM,clearanceDistanceToleranceM);
    assert.equal(report.problem4Closed,false);
    for(const [file,digest] of Object.entries(report.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  }
  const sources=new Set([...Object.keys(forward.sourceSha256),priorPath,forwardPath,
    'scripts/diagnose-trainer-forward-wheel-separation.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const benchPower={table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
    blend:prior.benchPower.blend,maps:forward.data.maps};
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const runs=await withTrainerRuntime('trainer-forward-wheel-separation-',patches,async runtime=>{
    stage(runtime);
    return Promise.all(prior.runs.map(row=>new Promise((resolve,reject)=>{
      const match=forward.airspeedBlend.find(test=>test.mode===row.mode&&test.step===row.step&&test.schedule.startMs===row.schedule.startMs);
      assert.ok(match);
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,prior:row,forward:match,benchPower,centerlineGuidance}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Ground-load diagnostic worker exited '+code));});
    })));
  });
  assert.equal(runs.length,8);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs&&r.step===.00025);
    assert.ok(b);
    const pairs=Object.fromEntries(Object.keys(variants).map(key=>{
      const large=a[key].lastSeparation,small=b[key].lastSeparation;
      const disposition=run=>[run.reason,!!run.rotation,!!run.rotationEstablished,run.lastSeparation?.phase??null];
      assert.deepEqual(disposition(a[key]),disposition(b[key]));
      return [key,large&&small?{speedDeltaMs:Math.abs(large.after.speedMs-small.after.speedMs),
        pitchDeltaDeg:Math.abs(large.after.pitchDeg-small.after.pitchDeg),distanceDeltaM:Math.abs(large.after.distanceM-small.after.distanceM)}:null];
    }));
    return {mode:a.mode,schedule:a.schedule,pairs};
  });
  assert.equal(comparisons.length,4);
  writeFileSync(output,JSON.stringify({schemaVersion:1,rotationTriggerMs,clearanceDistanceToleranceM,
    trainerValidated:false,problem4Closed:false,clearanceRetested:false,
    scope:'Calm-air runs through first all-wheel separation. Thrust-only and wash-only replays isolate the changed curve. Fixed-pose load swaps use identical state and actuators.',
    runs,comparisons,sourceSha256})+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await diagnose(workerData));
