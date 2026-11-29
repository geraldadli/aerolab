import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath = 'docs/trainer-early-rudder-verification.json';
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

function addResearchDiagnostics(runtime) {
  const takeoffPath = path.join(runtime,'calm-takeoff.js');
  let takeoff = readFileSync(takeoffPath,'utf8').replace(/\r\n/g,'\n');
  // Reproduce the earlier 3 m/s rudder branch. The archived terminal state is
  // checked in every replay before interpreting the contact and force data.
  takeoff = insert(takeoff,'  }\n  return {requested,pitchTargetDeg:',`  }else if(phase==='accelerate'&&v.speed>=3){
    const neutral={elevatorDeg:0,aileronDeg:0,rudderDeg:0};
    const yaw0=aero(neutral)[2], yawPerDeg=aero({...neutral,rudderDeg:1})[2]-yaw0;
    if(Math.abs(yawPerDeg)<1e-9)throw new RangeError('Insufficient ground rudder authority.');
    requested.rudderDeg=(target[2]-yaw0)/yawPerDeg;
  }
  return {requested,pitchTargetDeg:`);
  takeoff = insert(takeoff,'events.push(...result.events);',
    'events.push(...result.events.map(event=>({...event,startTime,initialActuators,requested:command.requested})));');
  writeFileSync(takeoffPath,takeoff);

  const wheelPath = path.join(runtime,'wheel-contact.js');
  let wheel = readFileSync(wheelPath,'utf8').replace(/\r\n/g,'\n');
  wheel = insert(wheel,'const before=s.timeS;', 'const before=s.timeS,beforeState=s;');
  wheel = insert(wheel,`current.contacts.forEach((c,j)=>{if(c.geometricContact!==previous.contacts[j].geometricContact)events.push({wheel:c.id,type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS]});});`,
    `current.contacts.forEach((c,j)=>{
      const prior=previous.contacts[j];
      if(c.geometricContact!==prior.geometricContact)events.push({wheel:c.id,type:c.geometricContact?'contact':'separation',
        timeBracketS:[before,s.timeS],beforeState,afterState:s});
      if(!c.loaded&&prior.loaded)events.push({wheel:c.id,type:'unload',timeBracketS:[before,s.timeS],beforeState,afterState:s});
    });`);
  writeFileSync(wheelPath,wheel);

  function insert(source,before,after) {
    assert.equal(source.split(before).length,2,'Research insertion point changed: '+before);
    return source.replace(before,after);
  }
}

async function runCase({runtime,files,id,powerLimitW,reference}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{calibratedAirLoads},
    {propulsionLoads},{wheelContactLoads},{actuatorRamp},
    {bodyToWorld,eulerFromQuaternion,quaternionFromEuler,rigidBodyDerivative},{add}] = await Promise.all([
      'trainer-3d','calibrated-ground','calm-takeoff','calibrated-air',
      'trainer-propulsion','wheel-contact','flight-actuators','rigid-body','ground-math'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const gear = bench.gearProfile.gear;
  const weightN = bench.body.massKg*bench.gravityMs2;
  const options = {powerLimitW,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)}};
  const tailGroundEffect = id!=='propwash';
  const axial = {tailGroundEffect,propwash:true,wakeRedirection:'both'};
  const wingSwirl = {...axial,wingSwirl:'section',swirlTorqueFraction:.54};
  const model = installationOptions=>createCalmTakeoff(bench,{...options,installationOptions});
  const {environment:wingGround} = model(null);
  const freeAir = {...wingGround,groundEffect:null};
  const {environment:tailGround} = model({tailGroundEffect,propwash:false});
  const {environment:axialOnly} = model(axial);
  const {environment:withWingSwirl} = model(wingSwirl);
  const {environment:withHorizontalSwirl} = model({...wingSwirl,tailSwirl:'horizontal-only'});

  const cases = reference.cases.map(({mode,runs})=>{
    const prior = runs.find(row=>row.enableMs===3);
    assert.ok(prior.earlySeparation);
    const active = model({...wingSwirl,tailSwirl:true,finSwirlTransport:mode});
    assert.equal(active.controller.rotationSpeedMs,11);
    const run = runCalmTakeoff(active,{maxSubstepS:reference.integration.maxSubstepS});
    assert.equal(run.reason,prior.reason);
    assert.equal(run.rotation,null);
    assert.equal(run.liftoff,null);
    const end = loadSample(run.state,run.actuators);
    assert.ok(Math.abs(end.speedMs-prior.terminal.speedMs)<1e-9);
    assert.ok(Math.abs(end.pitchDeg-prior.terminal.pitchDeg)<1e-9);
    assert.equal(end.timeS,prior.terminal.timeS);
    assert.equal(end.controls.elevatorDeg,0);
    assert.ok(end.wheels.every(w=>w.normalN===0&&w.gapM>0));
    const history = [...[6,7,8,8.5].flatMap(targetSpeedMs=>{
      const row = run.trace.find(r=>r.airspeedMs>=targetSpeedMs);
      return row?[{targetSpeedMs,...loadSample(row.state,row.actuators)}]:[];
    }),...run.trace.slice(-8).map(row=>loadSample(row.state,row.actuators)),end].sort((a,b)=>a.timeS-b.timeS);
    const contactEvents = gear.wheels.map(({id:wheel})=>{
      const lastEvent = type=>run.events.findLast(e=>e.wheel===wheel&&e.type===type);
      const unload = lastEvent('unload'), separation = lastEvent('separation');
      assert.ok(unload && separation);
      return {wheel,unload:bounds(unload),separation:bounds(separation)};
    }).sort((a,b)=>a.separation.bracketS[1]-b.separation.bracketS[1]);
    const lastRelease = contactEvents.at(-1).separation;
    const lastWheels = contactEvents.filter(event=>event.separation.bracketS[1]===lastRelease.bracketS[1])
      .map(event=>event.wheel).sort();
    assert.ok(lastRelease.after.wheels.every(w=>w.normalN===0&&w.gapM>=0));
    console.log(JSON.stringify({id,mode,step:reference.integration.maxSubstepS,speedMs:end.speedMs,
      pitchDeg:end.pitchDeg,order:contactEvents.map(x=>x.wheel),normalN:history.at(-2).wheels.map(x=>x.normalN),
      verticalSpeedUpMs:lastRelease.after.verticalSpeedUpMs,
      airUpN:end.airUpN,netUpWithoutWheelsN:end.netUpWithoutWheelsN,
      netUpWithoutAxialWashAndSwirlN:end.netUpWithoutAxialWashAndSwirlN,
      pitchMomentNm:end.pitchMomentNm}));
    return {mode,reason:run.reason,rotationTriggerMs:11,history,contactEvents,lastWheels,terminal:end};

    function bounds(event) {
      const sampleAt = state=>loadSample(state,
        actuatorRamp(event.initialActuators,event.requested,Math.max(0,state.timeS-event.startTime)).achieved);
      return {bracketS:event.timeBracketS,before:sampleAt(event.beforeState),after:sampleAt(event.afterState)};
    }

    function loadSample(state,controls) {
      const q = state.orientationBodyToWorld;
      const [bank,pitch,heading] = eulerFromQuaternion(q);
      const loads = env=>calibratedAirLoads(bench.air,state,env,controls);
      const air = loads(active.environment);
      const progression = [freeAir,wingGround,tailGround,axialOnly,withWingSwirl,withHorizontalSwirl].map(loads);
      const prop = propulsionLoads(active.propulsion,state,active.environment,controls.throttle);
      const contact = wheelContactLoads(gear,state);
      const up = load=>-bodyToWorld(q,load.forceBodyN)[2];
      const difference = f=>[...progression,air].map((value,i)=>f(value)-(i?f(progression[i-1]):0));
      const forceTerms = ['freeAir','wingGround','tailGroundAndInterference','axialPropwash','wingSwirl','horizontalTailSwirl','finSwirl'];
      const record = f=>Object.fromEntries(forceTerms.map((key,i)=>[key,f[i]]));
      const vertical = record(difference(up));
      const pitchMomentNm = {...record(difference(load=>load.momentBodyNm[1])),
        propeller:prop.momentBodyNm[1],wheels:contact.momentBodyNm[1]};
      const netUpWithoutWheelsN = up(air)+up(prop)-weightN;
      const verticalAccelerationMs2 = (netUpWithoutWheelsN-contact.forceWorldN[2])/bench.body.massKg;
      const derivatives = rigidBodyDerivative(bench.body,state,{forceBodyN:add(air.forceBodyN,prop.forceBodyN),
        momentBodyNm:add(add(air.momentBodyNm,prop.momentBodyNm),contact.momentBodyNm),
        forceWorldN:add(contact.forceWorldN,[0,0,weightN])});
      assert.ok(Math.abs(verticalAccelerationMs2+derivatives.velocityWorldDotMs2[2])<1e-9);
      assert.ok(Math.abs(air.momentBodyNm[1]+prop.momentBodyNm[1]+contact.momentBodyNm[1]-
        Object.values(pitchMomentNm).reduce((sum,value)=>sum+value,0))<1e-9);
      // Keep the state, payload, heading, rate, and forward velocity fixed.
      // This is a force sensitivity to pitch, not a second ground trajectory.
      let levelPitchAirUpN = null;
      if (air.airspeedMs>=8) {
        const levelQ = quaternionFromEuler(bank,0,heading);
        const levelAir = calibratedAirLoads(bench.air,{...state,orientationBodyToWorld:levelQ},active.environment,controls);
        levelPitchAirUpN = -bodyToWorld(levelQ,levelAir.forceBodyN)[2];
      }
      return {timeS:state.timeS,speedMs:air.airspeedMs,runwayDistanceM:state.positionWorldM[0],
        pitchDeg:pitch*degrees,pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,
        pitchAccelerationDegS2:derivatives.angularVelocityBodyDotRadS2[1]*degrees,alphaDeg:air.conditions?.alphaDeg??null,
        verticalSpeedUpMs:-state.velocityWorldMs[2],verticalAccelerationMs2,controls,
        verticalN:{...vertical,thrust:up(prop),weight:weightN,wheelNormal:-contact.forceWorldN[2]},
        pitchMomentNm,airUpN:up(air),netUpWithoutWheelsN,levelPitchAirUpN,
        netUpWithoutAxialWashAndSwirlN:up(progression[2])+up(prop)-weightN,
        wheels:contact.contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}))};
    }
  });
  return {integration:reference.integration,cases};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-early-rudder-wheel-separation.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const reference = readRepo(referencePath);
  for (const [file,digest] of Object.entries(reference.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale earlier rudder evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.swirlTorqueFraction,.54);
  assert.equal(reference.problem4Closed,false);
  const {files} = trainerResearchInputs(directory);
  const cases = await withTrainerRuntime('trainer-early-rudder-wheel-',patches,async runtime=>{
    addResearchDiagnostics(runtime);
    return Promise.all(reference.cases.map(async ({id,powerLimitW,steps})=>{
      const runs = await Promise.all(steps.map(reference=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,reference}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Wheel separation worker exited '+code)));
      })));
      const comparison = runs[0].cases.map((coarse,index)=>{
        const fine = runs[1].cases[index];
        assert.equal(coarse.mode,fine.mode);
        return {mode:coarse.mode,
          reasonAgrees:coarse.reason===fine.reason,
          lastWheelsAgree:coarse.lastWheels.join(',')===fine.lastWheels.join(','),
          speedDeltaMs:Math.abs(coarse.terminal.speedMs-fine.terminal.speedMs),
          pitchDeltaDeg:Math.abs(coarse.terminal.pitchDeg-fine.terminal.pitchDeg)};
      });
      return {id,powerLimitW,runs,comparison};
    }));
  });
  assert.equal(cases.flatMap(c=>c.runs.flatMap(r=>r.cases)).length,12);
  const source = [referencePath,'scripts/diagnose-trainer-early-rudder-separation.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['wheel-contact','calm-takeoff','calibrated-air',
      'calibrated-ground','flight-actuators','trainer-3d','trainer-installation','trainer-ground-effect',
      'trainer-fin-swirl-transport','trainer-propulsion','rigid-body','ground-math'].map(f=>'simulation/runtime/'+f+'.js')];
  const report = {schemaVersion:1,rotationTriggerMs:11,rudderEnableMs:3,swirlTorqueFraction:.54,trainerValidated:false,
    problem4Closed:false,cases,sourceSha256:Object.fromEntries(source.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
