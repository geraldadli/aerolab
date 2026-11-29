import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const auditPath = 'docs/trainer-ground-yaw-authority.json';
const data = {
  groundEffectTable:'simulation/data/trainer-ground-effect-v1.json',
  installationTable:'simulation/data/trainer-installation-v1.json',
  swirlPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailSwirlPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const enableSpeeds = [6,5,3];
const readRepo = file=>read(path.join(repo,file));
const degrees = 180/Math.PI;

function stageEarlierRudder(runtime) {
  const file = path.join(runtime,'calm-takeoff.js');
  let text = readFileSync(file,'utf8').replace(/\r\n/g,'\n');
  const replace = (before,after)=>{
    assert.equal(text.split(before).length,2,'Early rudder insertion point changed.');
    text = text.replace(before,after);
  };
  replace("'installationTable','installationOptions'].includes(key)", "'installationTable','installationOptions','groundRudderEnableMs'].includes(key)");
  replace('installationOptions=null}=options;', `installationOptions=null,groundRudderEnableMs=7}=options;
  if (!Number.isFinite(groundRudderEnableMs) || groundRudderEnableMs<=0 || groundRudderEnableMs>7) {
    throw new RangeError('Early ground rudder enable speed must be in (0, 7] m/s.');
  }`);
  replace('lateralControlEnableMs:7}', 'lateralControlEnableMs:7,groundRudderEnableMs}');
  replace('  }\n  return {requested,pitchTargetDeg:', `  }else if(phase==='accelerate'&&v.speed>=c.groundRudderEnableMs){
    // Below the existing lateral-control threshold only the rudder is active.
    const neutral={elevatorDeg:0,aileronDeg:0,rudderDeg:0};
    const yaw0=aero(neutral)[2], yawPerDeg=aero({...neutral,rudderDeg:1})[2]-yaw0;
    if(Math.abs(yawPerDeg)<1e-9)throw new RangeError('Insufficient ground rudder authority.');
    requested.rudderDeg=(target[2]-yaw0)/yawPerDeg;
  }
  return {requested,pitchTargetDeg:`);
  writeFileSync(file,text);
}

async function runCase({runtime,files,id,powerLimitW,reference}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{assessFlightSite,createFlightSite}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-climb','flight-actuators',
      'rigid-body','wheel-contact','flight-site'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const settings = {stabilizeClimbLimit:true,powerLimitW,groundEffectTable:readRepo(data.groundEffectTable),
    installationTable:{...readRepo(data.installationTable),swirlPolar:readRepo(data.swirlPolar),
      tailSwirlPolar:readRepo(data.tailSwirlPolar)}};
  const installationOptions = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',
    swirlTorqueFraction:.54,tailSwirl:true};
  const {integration} = reference;
  const spanM = bench.air.trainer.data.model.spanM;

  function simulate(mode,groundRudderEnableMs) {
    const model = createCalmClimb(bench,{...settings,groundRudderEnableMs,
      installationOptions:{...installationOptions,finSwirlTransport:mode}});
    const {controller,environment} = model.takeoff;
    assert.equal(controller.rotationSpeedMs,11);
    assert.equal(controller.lateralControlEnableMs,7);
    assert.equal(controller.groundRudderEnableMs,groundRudderEnableMs);
    const flight = runCalmClimb(model,{...integration,observationEndS:15});
    const takeoff = flight.baseline;
    const trace = flight.trace.filter(row=>row.phase!=='climb');
    assert.ok(flight.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], previous = flight.trace[i-1];
      return value>=limit.min&&value<=limit.max&&(!previous||
        Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
    })));
    for (let i=1;i<trace.length;i++) {
      const row = trace[i], previous = trace[i-1];
      if (previous.phase!=='accelerate') continue;
      if (previous.airspeedMs<groundRudderEnableMs) assert.equal(row.command.requested.rudderDeg,0);
      if (previous.airspeedMs<controller.lateralControlEnableMs) assert.equal(row.command.requested.aileronDeg,0);
    }
    const speeds = [3,5,6,7,8,9,10];
    const acceleration = trace.filter(r=>r.phase==='accelerate');
    const sample = state=>{
      const airflow = airRelativeVelocityBody(state,environment.windWorldMs);
      const speedMs = Math.hypot(...airflow);
      const yawRateRadS = state.angularVelocityBodyRadS[2];
      const [roll,pitch,yaw] = eulerFromQuaternion(state.orientationBodyToWorld);
      return {timeS:state.timeS,speedMs,distanceM:state.positionWorldM[0],crossTrackM:state.positionWorldM[1],
        headingDeg:yaw*degrees,bankDeg:roll*degrees,pitchDeg:pitch*degrees,yawRateDegS:yawRateRadS*degrees,
        sideslipDeg:Math.atan2(airflow[1],Math.hypot(airflow[0],airflow[2]))*degrees,
        rHat:speedMs?yawRateRadS*spanM/(2*speedMs):0};
    };
    const record = row=>({...sample(row.state),rudderDeg:row.actuators.rudderDeg,
      requestedRudderDeg:row.command?.requested.rudderDeg??0});
    const groundRoll = speeds.flatMap(targetSpeedMs=>{
      const row = acceleration.find(r=>r.airspeedMs>=targetSpeedMs);
      return row?[{targetSpeedMs,...record(row)}]:[];
    });
    const firstRudder = acceleration.find(r=>Math.abs(r.actuators.rudderDeg)>1e-8);
    const last = sample(takeoff.state);
    const wheels = wheelContactLoads(bench.gearProfile.gear,takeoff.state).contacts
      .map(({id,gapM,normalN})=>({id,gapM,normalN}));
    const earlySeparation = takeoff.reason==='Uncommanded liftoff before rotation.';
    if (earlySeparation) {
      assert.equal(takeoff.rotation,null);
      assert.equal(takeoff.liftoff,null);
      assert.ok(last.speedMs<11&&wheels.every(w=>w.gapM>0&&w.normalN===0));
    }
    const site = assessFlightSite(flight.envelope,createFlightSite(),flight.trace,{sourceRunOk:flight.ok});
    const saturatedTicks = Object.fromEntries(['rudderDeg','aileronDeg','elevatorDeg'].map(key=>
      [key,trace.filter(row=>row.actuatorStatus?.saturated[key]).length]));
    const result = {enableMs:groundRudderEnableMs,reason:flight.reason,earlySeparation,
      terminal:{...last,wheels,controls:takeoff.actuators},groundRoll,firstRudder:firstRudder?record(firstRudder):null,
      saturatedTicks,rotation:takeoff.rotation,liftoff:takeoff.liftoff,site:site.status,flightPassed:flight.ok,
      clearanceDistanceM:flight.clearanceEvent?.positionWorldM[0]??null};
    console.log(JSON.stringify({id,step:integration.maxSubstepS,mode,enable:groundRudderEnableMs,reason:result.reason,
      terminal:last.speedMs,yawRateDegS:last.yawRateDegS,headingDeg:last.headingDeg,rotation:result.rotation?.airspeedMs}));
    return result;
  }

  const cases = reference.cases.map(({mode,reason,terminal,rejected,saturatedRudderTicks})=>{
    if (id==='combined' && integration.maxSubstepS===.0005) {
      const baseline = simulate(mode,7);
      assert.equal(baseline.reason,reason);
      assert.ok(Math.abs(baseline.terminal.speedMs-terminal.speedMs)<1e-9);
      assert.ok(Math.abs(baseline.terminal.yawRateDegS-terminal.yawRateDegS)<1e-9);
      assert.equal(baseline.saturatedTicks.rudderDeg,saturatedRudderTicks);
    }
    return {mode,baseline:{reason,terminalSpeedMs:terminal.speedMs,rejectedYawRateDegS:rejected.yawRateDegS,
      saturatedRudderTicks},runs:enableSpeeds.map(speed=>simulate(mode,speed))};
  });
  return {integration,cases};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-early-rudder-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const audit = readRepo(auditPath);
  for (const [file,digest] of Object.entries(audit.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale yaw authority evidence: '+file);
  }
  assert.equal(audit.rotationTriggerMs,11);
  assert.equal(audit.swirlTorqueFraction,.54);
  assert.equal(audit.problem4Closed,false);
  const {files} = trainerResearchInputs(directory);
  const cases = await withTrainerRuntime('trainer-early-rudder-',patches,async runtime=>{
    stageEarlierRudder(runtime);
    return Promise.all(audit.cases.map(async ({id,powerLimitW,runs:references})=>{
      const steps = await Promise.all(references.map(reference=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,reference}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Early rudder worker exited '+code)));
      })));
      const comparison = steps[0].cases.flatMap(({mode,runs},i)=>runs.map((a,j)=>{
        const b = steps[1].cases[i].runs[j];
        const clearanceDeltaM = a.clearanceDistanceM===null||b.clearanceDistanceM===null?null:
          Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
        return {mode,enableMs:a.enableMs,
          outcomeAgrees:a.reason===b.reason&&!!a.rotation===!!b.rotation&&!!a.liftoff===!!b.liftoff&&a.flightPassed===b.flightPassed,
          terminalSpeedDeltaMs:Math.abs(a.terminal.speedMs-b.terminal.speedMs),
          terminalHeadingDeltaDeg:Math.abs(a.terminal.headingDeg-b.terminal.headingDeg),
          clearanceDeltaM,clearanceLimitM:.05,clearanceWithinLimit:clearanceDeltaM===null?null:clearanceDeltaM<=.05};
      }));
      return {id,powerLimitW,steps,comparison};
    }));
  });
  assert.equal(cases.flatMap(c=>c.comparison).length,18);
  const inputs = [auditPath,'scripts/verify-trainer-early-rudder.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(data),...patches.map(p=>'simulation/'+p),...['calm-takeoff','calm-climb','wheel-contact',
      'trainer-3d','calibrated-air','trainer-fin-swirl-transport','flight-actuators'].map(f=>'simulation/runtime/'+f+'.js')];
  const report = {schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,
    baselineEnableMs:7,earlyEnableSpeedsMs:enableSpeeds,aileronEnableMs:7,swirlTorqueFraction:.54,cases,
    sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
