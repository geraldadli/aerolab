import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const priorPath = 'docs/trainer-fin-swirl-transport-verification.json';
const data = {
  groundEffectTable:'simulation/data/trainer-ground-effect-v1.json',
  installationTable:'simulation/data/trainer-installation-v1.json',
  swirlPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailSwirlPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const readRepo = file=>read(path.join(repo,file));
const deg = 180/Math.PI;

function captureRejectedAirStage(runtime) {
  const file = path.join(runtime,'calm-takeoff.js');
  let text = readFileSync(file,'utf8');
  const change = (from,to)=>{
    assert.equal(text.split(from).length,2,'Takeoff diagnostic insertion point changed.');
    text = text.replace(from,to);
  };
  change('  const trace=[],events=[];', '  let rejectedAirStage=null;\n  const trace=[],events=[];');
  change('        const air=calibratedAirLoads(model.bench.air,stage,environment,achieved),prop=propulsionLoads(model.propulsion,stage,environment,achieved.throttle);',
    `        let air;
        try { air=calibratedAirLoads(model.bench.air,stage,environment,achieved); }
        catch(error){ rejectedAirStage={state:stage,actuators:achieved,reason:error.message};throw error; }
        const prop=propulsionLoads(model.propulsion,stage,environment,achieved.throttle);`);
  change('    trace,events,diagnostics:', '    trace,events,rejectedAirStage,diagnostics:');
  writeFileSync(file,text);
}

async function runCase({runtime,files,id,powerLimitW,integration,prior}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff,takeoffCommand},
    {calibratedAirLoads},{propulsionLoads},{wheelContactLoads},{ACTUATOR_LIMITS,actuatorRamp},
    {bodyToWorld,worldToBody,airRelativeVelocityBody,eulerFromQuaternion,rigidBodyDerivative},{cross,dot}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion',
      'wheel-contact','flight-actuators','rigid-body','ground-math'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const options = {powerLimitW,groundEffectTable:readRepo(data.groundEffectTable),
    installationTable:{...readRepo(data.installationTable),swirlPolar:readRepo(data.swirlPolar),
      tailSwirlPolar:readRepo(data.tailSwirlPolar)}};
  const installation = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54};
  const horizontal = createCalmTakeoff(bench,{...options,installationOptions:{...installation,tailSwirl:'horizontal-only'}});
  const gear = bench.gearProfile.gear;
  const lookupLimits = bench.air.trainer.data.limits;
  assert.deepEqual(lookupLimits.rHat,[-.01,.01]);
  const spanM = bench.air.trainer.data.model.spanM;
  const rudder = ACTUATOR_LIMITS.rudderDeg;
  const cases = prior.map(earlier=>{
    const model = createCalmTakeoff(bench,{...options,installationOptions:{...installation,
      tailSwirl:true,finSwirlTransport:earlier.mode}});
    assert.equal(model.controller.rotationSpeedMs,11);
    assert.equal(model.controller.lateralControlEnableMs,7);
    assert.deepEqual(model.controller,horizontal.controller);
    const run = runCalmTakeoff(model,{maxSubstepS:integration.maxSubstepS});
    assert.equal(run.reason,earlier.reason);
    assert.equal(run.rotation,null);
    assert.equal(run.liftoff,null);
    assert.ok(run.rejectedAirStage,'Expected to capture the integration stage that failed the aerodynamic check.');
    assert.equal(run.rejectedAirStage.reason,run.reason);
    const rejected = kinematics(run.rejectedAirStage.state,model.environment);
    const terminal = kinematics(run.state,model.environment);
    assert.ok(Math.abs(terminal.speedMs-earlier.terminal.speedMs)<1e-9);
    assert.ok(terminal.speedMs<=8 && rejected.speedMs>8 && Math.abs(rejected.rHat)>.01);
    assert.ok(run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], previous = run.trace[i-1];
      return value>=limit.min&&value<=limit.max&&(!previous||
        Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
    })));
    const targets = [3,5,6.9,7,7.3,7.6].map(target=>[target,run.trace.find(r=>r.airspeedMs>=target)]);
    const firstRudderMovement = run.trace.find(r=>Math.abs(r.actuators.rudderDeg)>1e-8);
    const lastNoseLoad = run.trace.findLast(r=>r.contacts.find(c=>c.id==='nose').normalN>0);
    assert.ok(firstRudderMovement && lastNoseLoad);
    const sample = (row,targetSpeedMs=null)=>budget(model,row.state,row.actuators,targetSpeedMs);
    const samples = targets.map(([target,row])=>sample(row,target));
    const atEnd = budget(model,run.state,run.actuators);
    assert.ok(Math.abs(atEnd.finActualYawNm-earlier.terminal.finYawNm)<1e-9);
    assert.equal(atEnd.wheels.find(w=>w.id==='nose').normalN,0);
    const saturatedRudder = run.trace.filter(r=>r.actuatorStatus?.saturated.rudderDeg);
    assert.equal(saturatedRudder.length>0,earlier.saturation.includes('rudderDeg'));
    return {mode:earlier.mode,reason:run.reason,samples,terminal:atEnd,
      firstRudderMovement:sample(firstRudderMovement),lastNoseLoad:sample(lastNoseLoad),
      saturatedRudderTicks:saturatedRudder.length,
      rejected:{...rejected,actuators:run.rejectedAirStage.actuators}};
  });
  console.log('Replayed '+id+' at '+integration.maxSubstepS+' s, both reduced-swirl transport trends.');
  return {integration,cases};

  function kinematics(state,environment) {
    const [x,y,z] = airRelativeVelocityBody(state,environment.windWorldMs);
    const speedMs = Math.hypot(x,y,z);
    const rate = state.angularVelocityBodyRadS[2];
    return {timeS:state.timeS,speedMs,headingDeg:eulerFromQuaternion(state.orientationBodyToWorld)[2]*deg,
      yawRateDegS:rate*deg,rHat:rate*spanM/(2*speedMs),
      supportedYawRateDegS:.01*2*speedMs/spanM*deg};
  }

  function budget(model,state,actuators,targetSpeedMs=null) {
    const control = takeoffCommand(model,state,actuators,'accelerate');
    const atRudder = (rudderDeg,environment=model.environment)=>
      calibratedAirLoads(bench.air,state,environment,{...actuators,rudderDeg});
    const actualAir = atRudder(actuators.rudderDeg);
    const neutral = atRudder(0).momentBodyNm[2];
    const otherAirYawNm = atRudder(0,horizontal.environment).momentBodyNm[2];
    const finNeutralYawNm = neutral-otherAirYawNm;
    assert.ok(Math.abs(finNeutralYawNm-atRudder(0).installation.tailSwirl.verticalTail.yawNm)<1e-9);
    const rudderYawNm = actualAir.momentBodyNm[2]-neutral;
    const sweep = Array.from({length:17},(_,i)=>{
      const deflectionDeg = rudder.min+i*(rudder.max-rudder.min)/16;
      return {deflectionDeg,yawNm:atRudder(deflectionDeg).momentBodyNm[2]-neutral};
    });
    const best = sweep.reduce((a,b)=>a.yawNm>b.yawNm?a:b);
    const nextTarget = {...control.requested,rudderDeg:best.deflectionDeg};
    const nextAngle = actuatorRamp(actuators,nextTarget,model.controller.periodS).achieved.rudderDeg;
    const wheels = wheelContactLoads(gear,state);
    const prop = propulsionLoads(model.propulsion,state,model.environment,actuators.throttle);
    const yawMomentNm = actualAir.momentBodyNm[2]+prop.momentBodyNm[2]+wheels.momentBodyNm[2];
    assert.ok(Math.abs(yawMomentNm-finNeutralYawNm-rudderYawNm-otherAirYawNm-prop.momentBodyNm[2]-wheels.momentBodyNm[2])<1e-9);
    const derivatives = rigidBodyDerivative(bench.body,state,{forceBodyN:actualAir.forceBodyN,forceWorldN:wheels.forceWorldN,
      momentBodyNm:actualAir.momentBodyNm.map((m,i)=>m+prop.momentBodyNm[i]+wheels.momentBodyNm[i])});
    const eachWheel = wheels.contacts.map((contact,i)=>{
      const wheel = gear.wheels[i], q = state.orientationBodyToWorld;
      const [fx,fy] = bodyToWorld(q,[Math.cos(wheel.headingRad),Math.sin(wheel.headingRad),0]);
      const norm = Math.hypot(fx,fy), side = [-fy/norm,fx/norm,0];
      const yawArm = cross(wheel.offsetBodyM,worldToBody(q,side))[2];
      const yawNm = cross(wheel.offsetBodyM,worldToBody(q,contact.forceWorldN))[2];
      const rollingDemand = wheel.rollingCoefficient?Math.tanh(contact.rollingVelocityMs/wheel.slipRegularizationMs):0;
      const maxLateralForceN = contact.normalN*wheel.lateralCoefficient/Math.hypot(1,rollingDemand);
      const sideYawNm = yawArm*dot(contact.forceWorldN,side);
      const lateralYawCapNm = Math.abs(yawArm)*maxLateralForceN;
      assert.ok(Math.abs(sideYawNm)<=lateralYawCapNm+1e-9);
      return {id:wheel.id,normalN:contact.normalN,gapM:contact.gapM,headingDeg:wheel.headingRad*deg,
        yawNm,sideYawNm,lateralYawCapNm,sideSlipMs:contact.lateralVelocityMs};
    });
    assert.ok(Math.abs(eachWheel.reduce((sum,w)=>sum+w.yawNm,0)-wheels.momentBodyNm[2])<1e-9);
    return {targetSpeedMs,...kinematics(state,model.environment),rudderDeg:actuators.rudderDeg,
      rudderRequestedDeg:control.requested.rudderDeg,finNeutralYawNm,
      finActualYawNm:actualAir.installation.tailSwirl.verticalTail.yawNm,rudderYawNm,
      bestRudder:best,bestNextTickRudder:{deflectionDeg:nextAngle,yawNm:atRudder(nextAngle).momentBodyNm[2]-neutral},
      wheels:eachWheel,otherAirYawNm,propYawNm:prop.momentBodyNm[2],wheelYawNm:wheels.momentBodyNm[2],
      yawMomentNm,yawMomentAtBestRudderNm:yawMomentNm-rudderYawNm+best.yawNm,
      yawAccelerationDegS2:derivatives.angularVelocityBodyDotRadS2[2]*deg};
  }
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-ground-yaw-authority.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const previous = readRepo(priorPath);
  for (const [file,digest] of Object.entries(previous.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale fin transport evidence: '+file);
  }
  assert.equal(previous.rotationTriggerMs,11);
  assert.equal(previous.problem4Closed,false);
  const {files} = trainerResearchInputs(directory);
  const cases = await withTrainerRuntime('trainer-ground-yaw-',patches,async runtime=>{
    captureRejectedAirStage(runtime);
    return Promise.all(previous.cases.map(async ({id,powerLimitW,steps})=>{
      const runs = await Promise.all(steps.map(({integration,variations})=>new Promise((resolve,reject)=>{
        const prior = variations.find(v=>v.fraction===.54).modes;
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,integration,prior}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Ground yaw worker exited '+code)));
      })));
      const comparison = runs[0].cases.map((a,i)=>{
        const b = runs[1].cases[i];
        assert.equal(a.mode,b.mode);
        assert.equal(a.reason,b.reason);
        const speedDeltaMs = Math.abs(a.terminal.speedMs-b.terminal.speedMs);
        const yawRateDeltaDegS = Math.abs(a.terminal.yawRateDegS-b.terminal.yawRateDegS);
        return {mode:a.mode,speedDeltaMs,yawRateDeltaDegS};
      });
      return {id,powerLimitW,runs,comparison};
    }));
  });
  const source = [priorPath,'scripts/audit-trainer-ground-yaw-authority.mjs','scripts/stage-trainer-research.mjs',
    ...Object.values(data),...patches.map(p=>'simulation/'+p),...['wheel-contact','calm-takeoff','calibrated-air',
      'calibrated-ground','flight-actuators','trainer-3d','trainer-installation','trainer-fin-swirl-transport',
      'rigid-body','ground-math'].map(f=>'simulation/runtime/'+f+'.js')];
  const report = {schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,
    swirlTorqueFraction:.54,cases,sourceSha256:Object.fromEntries(source.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
