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

function stageGroundElevator(runtime) {
  const file = path.join(runtime,'calm-takeoff.js');
  let text = readFileSync(file,'utf8').replace(/\r\n/g,'\n');
  const replace = (before,after)=>{
    assert.equal(text.split(before).length,2,'Ground-elevator insertion point changed: '+before);
    text = text.replace(before,after);
  };
  replace("'installationTable','installationOptions'].includes(key)", "'installationTable','installationOptions','groundElevatorDeg'].includes(key)");
  replace('installationOptions=null}=options;', `installationOptions=null,groundElevatorDeg=0}=options;
  if (!Number.isFinite(groundElevatorDeg) || groundElevatorDeg<0 || groundElevatorDeg>ACTUATOR_LIMITS.elevatorDeg.max) {
    throw new RangeError('Ground elevator command must be a bounded nose-down deflection.');
  }`);
  replace('lateralControlEnableMs:7}', 'lateralControlEnableMs:7,groundElevatorDeg,groundRudderEnableMs:3}');
  replace('if(guidance)requested.throttle=guidance.throttle;', `if(guidance)requested.throttle=guidance.throttle;
  if(phase==='accelerate'&&v.speed>=c.groundRudderEnableMs)requested.elevatorDeg=c.groundElevatorDeg;`);
  replace('  }\n  return {requested,pitchTargetDeg:', `  }else if(phase==='accelerate'&&v.speed>=c.groundRudderEnableMs){
    const neutral={elevatorDeg:requested.elevatorDeg,aileronDeg:0,rudderDeg:0};
    const yaw0=aero(neutral)[2], yawPerDeg=aero({...neutral,rudderDeg:1})[2]-yaw0;
    if(Math.abs(yawPerDeg)<1e-9)throw new RangeError('Insufficient ground rudder authority.');
    requested.rudderDeg=(target[2]-yaw0)/yawPerDeg;
  }
  return {requested,pitchTargetDeg:`);
  writeFileSync(file,text);
}

async function runCase({runtime,files,id,powerLimitW,reference,commandsDeg}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion,bodyToWorld},{calibratedAirLoads},{propulsionLoads},
    {wheelContactLoads},{assessFlightSite,createFlightSite}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-climb','flight-actuators','rigid-body',
      'calibrated-air','trainer-propulsion','wheel-contact','flight-site'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const settings = {stabilizeClimbLimit:true,powerLimitW,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)}};
  const installationOptions = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',
    swirlTorqueFraction:.54,tailSwirl:true};
  const {integration} = reference;
  const weightN = bench.body.massKg*bench.gravityMs2;

  function simulate(mode,groundElevatorDeg) {
    const model = createCalmClimb(bench,{...settings,groundElevatorDeg,
      installationOptions:{...installationOptions,finSwirlTransport:mode}});
    const {controller,environment,propulsion} = model.takeoff;
    assert.equal(controller.rotationSpeedMs,11);
    assert.equal(controller.groundRudderEnableMs,3);
    assert.equal(controller.lateralControlEnableMs,7);
    const flight = runCalmClimb(model,{...integration,observationEndS:15});
    const takeoff = flight.baseline;
    const groundTrace = flight.trace.filter(row=>row.phase==='accelerate');
    assert.ok(flight.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], previous = flight.trace[i-1];
      return value>=limit.min&&value<=limit.max&&(!previous||
        Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
    })));
    for (let i=1;i<groundTrace.length;i++) {
      const row = groundTrace[i], previous = groundTrace[i-1];
      assert.equal(row.command.requested.elevatorDeg,previous.airspeedMs>=3?groundElevatorDeg:0);
      if (previous.airspeedMs<3) assert.equal(row.command.requested.rudderDeg,0);
      if (previous.airspeedMs<7) assert.equal(row.command.requested.aileronDeg,0);
    }
    const firstRotationCommand = flight.trace.find(row=>row.phase==='rotate'&&row.command);
    const rowSample = row=>measure(row.state,row.actuators);
    const groundRoll = [3,6,8,9,10,10.8,11].flatMap(targetSpeedMs=>{
      const row = groundTrace.find(r=>r.airspeedMs>=targetSpeedMs);
      return row?[{targetSpeedMs,...rowSample(row)}]:[];
    });
    const stop = measure(takeoff.state,takeoff.actuators);
    const earlySeparation = takeoff.reason==='Uncommanded liftoff before rotation.';
    if (earlySeparation) {
      assert.equal(takeoff.rotation,null);
      assert.ok(stop.speedMs<11&&stop.wheels.every(w=>w.gapM>0&&w.normalN===0));
    }
    const site = assessFlightSite(flight.envelope,createFlightSite(),flight.trace,{sourceRunOk:flight.ok});
    const from8 = groundTrace.filter(row=>row.airspeedMs>=8);
    const firstUnloaded = groundTrace.find(row=>row.contacts.some(c=>c.normalN===0));
    const lastGround = rowSample(groundTrace.at(-1));
    const noseDownCheck = groundTrace.find(row=>row.airspeedMs>=8)??groundTrace.at(-1);
    const airAtAngle = elevatorDeg=>calibratedAirLoads(bench.air,noseDownCheck.state,environment,
      {...noseDownCheck.actuators,elevatorDeg});
    const pitchMomentChangeNm = airAtAngle(groundElevatorDeg).momentBodyNm[1]-airAtAngle(0).momentBodyNm[1];
    if (groundElevatorDeg>0) assert.ok(pitchMomentChangeNm<0);
    const metrics = [...from8.map(row=>row.pitchDeg),...(earlySeparation?[stop.pitchDeg]:[])];
    const result = {groundElevatorDeg,outcome:flight.reason,earlySeparation,rotation:takeoff.rotation,liftoff:takeoff.liftoff,
      sustainedClimb:flight.sustained,flightPassed:flight.ok&&flight.fullyCalibrated&&site.ok,
      clearanceDistanceM:flight.clearanceEvent?.positionWorldM[0]??null,site:site.status,
      siteFailure:site.failure?{reason:site.failure.reason??null,status:site.failure.status??null}:null,
      firstRotationElevatorRequestDeg:firstRotationCommand?.command.requested.elevatorDeg??null,
      pitchRangeFrom8Deg:metrics.length?[Math.min(...metrics),Math.max(...metrics)]:null,pitchMomentChangeNm,
      groundRoll,firstUnloaded:firstUnloaded?rowSample(firstUnloaded):null,lastGround,stop};
    console.log(JSON.stringify({id,mode,step:integration.maxSubstepS,elevator:groundElevatorDeg,
      pitch:result.pitchRangeFrom8Deg,reason:result.outcome,speed:stop.speedMs,
      rotation:result.rotation?.airspeedMs,liftoff:result.liftoff?.airspeedMs,clearance:result.clearanceDistanceM}));
    return result;

    function measure(state,actuators) {
      const q = state.orientationBodyToWorld;
      const [bank,pitch,heading] = eulerFromQuaternion(q);
      const air = calibratedAirLoads(bench.air,state,environment,actuators);
      const prop = propulsionLoads(propulsion,state,environment,actuators.throttle);
      const up = load=>-bodyToWorld(q,load.forceBodyN)[2];
      const [u,v,w] = airRelativeVelocityBody(state,environment.windWorldMs);
      return {timeS:state.timeS,speedMs:air.airspeedMs,positionWorldM:state.positionWorldM,controls:actuators,
        bankDeg:bank*degrees,pitchDeg:pitch*degrees,headingDeg:heading*degrees,
        sideslipDeg:Math.atan2(v,Math.hypot(u,w))*degrees,yawRateDegS:state.angularVelocityBodyRadS[2]*degrees,
        pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,netUpWithoutWheelsN:up(air)+up(prop)-weightN,
        wheels:wheelContactLoads(bench.gearProfile.gear,state).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
    }
  }

  const cases = reference.cases.map(({mode,runs})=>{
    const archived = runs.find(r=>r.enableMs===3);
    if (id==='combined'&&integration.maxSubstepS===.0005) {
      const baseline = simulate(mode,0);
      assert.equal(baseline.outcome,archived.reason);
      assert.ok(Math.abs(baseline.stop.speedMs-archived.terminal.speedMs)<1e-9);
      assert.ok(Math.abs(baseline.stop.pitchDeg-archived.terminal.pitchDeg)<1e-9);
    }
    return {mode,baseline:{outcome:archived.reason,speedMs:archived.terminal.speedMs,pitchDeg:archived.terminal.pitchDeg},
      trials:commandsDeg.map(command=>simulate(mode,command))};
  });
  return {integration,cases};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-ground-elevator-verification.json'),...rawCommands] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const commandsDeg = rawCommands.length?rawCommands.map(Number):[.5,1,2];
  assert.ok(commandsDeg.every(x=>Number.isFinite(x)&&x>0&&x<=5));
  const reference = readRepo(referencePath);
  for (const [file,digest] of Object.entries(reference.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale earlier-rudder evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.swirlTorqueFraction,.54);
  assert.equal(reference.problem4Closed,false);
  const {files} = trainerResearchInputs(directory);
  const cases = await withTrainerRuntime('trainer-ground-elevator-',patches,async runtime=>{
    stageGroundElevator(runtime);
    return Promise.all(reference.cases.map(async ({id,powerLimitW,steps:references})=>{
      const steps = await Promise.all(references.map(reference=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,reference,commandsDeg}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Ground elevator worker exited '+code)));
      })));
      const comparison = steps[0].cases.flatMap(({mode,trials},i)=>trials.map((a,j)=>{
        const b = steps[1].cases[i].trials[j];
        const clearanceDeltaM = a.clearanceDistanceM===null||b.clearanceDistanceM===null?null:
          Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
        return {mode,groundElevatorDeg:a.groundElevatorDeg,
          outcomeAgrees:a.outcome===b.outcome&&!!a.rotation===!!b.rotation&&!!a.liftoff===!!b.liftoff&&a.flightPassed===b.flightPassed,
          stopSpeedDeltaMs:Math.abs(a.stop.speedMs-b.stop.speedMs),
          stopPitchDeltaDeg:Math.abs(a.stop.pitchDeg-b.stop.pitchDeg),
          clearanceDeltaM,clearanceLimitM:.05,clearanceWithinLimit:clearanceDeltaM===null?null:clearanceDeltaM<=.05};
      }));
      return {id,powerLimitW,steps,comparison};
    }));
  });
  assert.equal(cases.flatMap(c=>c.comparison).length,6*commandsDeg.length);
  const sourceFiles = [referencePath,'scripts/verify-trainer-ground-elevator.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['calm-takeoff','calm-climb','wheel-contact',
      'trainer-3d','calibrated-air','flight-actuators','trainer-propulsion','rigid-body','trainer-fin-swirl-transport'].map(f=>'simulation/runtime/'+f+'.js')];
  const report = {schemaVersion:1,rotationTriggerMs:11,rudderEnableMs:3,elevatorEnableMs:3,commandsDeg,trainerValidated:false,
    problem4Closed:false,cases,sourceSha256:Object.fromEntries(sourceFiles.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
