import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {LOW_ADVANCE_WAKE,wakeProfileAt} from '../simulation/runtime/trainer-propwash-profile.js';
import {axialWakeAt} from '../simulation/runtime/trainer-installation.js';

const referencePath = 'docs/trainer-installation-verification.json';
const wingPath = 'simulation/data/trainer-ground-effect-v1.json';
const installationPath = 'simulation/data/trainer-installation-v1.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch','trainer-low-advance-wake.runtime.patch'];

async function runCase({runtime,files,id,powerLimitW,integration,old}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {bodyToWorld,eulerFromQuaternion} = await fly('rigid-body');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const {wheelContactLoads} = await fly('wheel-contact');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const settings = {stabilizeClimbLimit:true,powerLimitW,groundEffectTable:read(path.join(repo,wingPath)),
    installationTable:read(path.join(repo,installationPath))};
  const tailGroundEffect = id!=='propwash';
  const model = createCalmClimb(bench,{...settings,installationOptions:{tailGroundEffect,propwash:true}});
  const noWash = createCalmClimb(bench,{...settings,installationOptions:{tailGroundEffect,propwash:false}});
  assert.equal(model.takeoff.controller.rotationSpeedMs,11);
  const run = runCalmClimb(model,{observationEndS:15,...integration});
  const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
  const saturated = run.trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
  const ratesOk = run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
    const value = row.actuators[key], prior = run.trace[i-1];
    return value>=limit.min && value<=limit.max &&
      (!prior || Math.abs(value-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
  }));
  const {rotation,liftoff,events} = run.baseline;
  const separation = events.filter(event=>event.type==='separation').slice(-3);
  const last = run.trace.at(-1);
  const terminal = loads(run.state,run.actuators);
  const previousAtSameState = loads(old.terminal,old.terminalLoad.controls);
  const result = {integration,accepted:run.ok && run.fullyCalibrated && site.ok && !saturated && ratesOk &&
    run.state.timeS>=15-1e-8,reason:run.reason,site:site.status,saturated,ratesOk,powerLimitW,rotationTriggerMs:11,
    rotation,liftoff,separation,clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,energyWh:run.energyWh,
    lastRecorded:{timeS:last.timeS,phase:last.phase,airspeedMs:last.airspeedMs,pitchDeg:last.pitchDeg},
    terminal,previousAtSameState:{...previousAtSameState,originalNetUpN:old.terminalLoad.netUpWithNoWheelReactionN,
      originalPropwashUpN:old.terminalLoad.netUpWithNoWheelReactionN-previousAtSameState.netUpWithoutPropwashOrWheelsN}};
  console.log(JSON.stringify({id,step:integration,accepted:result.accepted,reason:result.reason,
    rotation:rotation?.airspeedMs,terminal:terminal.airspeedMs,oldStateLift:previousAtSameState.propwashUpN,
    netUpN:terminal.netUpWithoutWheelsN}));
  return result;

  function loads(state,controls) {
    const {environment,propulsion} = model.takeoff;
    const air = calibratedAirLoads(bench.air,state,environment,controls);
    const base = calibratedAirLoads(bench.air,state,noWash.takeoff.environment,controls);
    const prop = propulsionLoads(propulsion,state,environment,controls.throttle);
    const upward = force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    const grossUp = upward(air.forceBodyN)+upward(prop.forceBodyN);
    const weightN = bench.body.massKg*bench.gravityMs2;
    const wheels = wheelContactLoads(bench.gearProfile.gear,state);
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],airspeedMs:air.airspeedMs,
      advanceRatio:prop.rpm>0?prop.axialAirspeedMs/(prop.rpm/60*propulsion.diameterM):null,
      pitchDeg:eulerFromQuaternion(state.orientationBodyToWorld)[1]*180/Math.PI,
      elevatorDeg:controls.elevatorDeg,propwashUpN:upward(air.forceBodyN)-upward(base.forceBodyN),
      propwashPitchMomentNm:air.momentBodyNm[1]-base.momentBodyNm[1],
      netUpWithoutWheelsN:grossUp-weightN,netUpWithoutPropwashOrWheelsN:upward(base.forceBodyN)+upward(prop.forceBodyN)-weightN,
      wheels:wheels.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
  }
}

function checkProfile() {
  const {diameterM,stationXOverDiameter,freestreamMs:axialMs,rpm,observed,reservedRadii} = LOW_ADVANCE_WAKE;
  const propellerRadiusM = diameterM/2, distanceM = stationXOverDiameter*diameterM;
  // Use the same original disk load for both curves. Compare shape relative to
  // the acceleration at 0.4R because the plotted thrust was not independently measured.
  const inducedMs = axialMs;
  const wake = axialWakeAt(distanceM,propellerRadiusM,axialMs,inducedMs);
  const refined = wakeProfileAt({distanceM,propellerRadiusM,axialMs,rpm,wake});
  const original = radius=>{
    const t = Math.max(0,Math.min(1,(radius/wake.radiusM-.75)/.5));
    return wake.speedIncreaseMs*(1-t*t*(3-2*t));
  };
  const normalization = observed.find(([radius])=>radius===.4)[1]-1;
  const rows = observed.filter(([radius])=>reservedRadii.includes(radius)).map(([radius,value])=>({
    radius,measured:(value-1)/normalization,original:original(radius*propellerRadiusM)/original(.4*propellerRadiusM),
    refined:refined(radius*propellerRadiusM)/refined(.4*propellerRadiusM),
  }));
  const rmse = choice=>Math.sqrt(rows.reduce((sum,row)=>sum+(row[choice]-row.measured)**2,0)/rows.length);
  const integrated = profile=>{
    const step = propellerRadiusM/400;
    let momentum = 0;
    for (let i=0;i<500;i++) {
      const radius = (i+.5)*step, delta = profile(radius);
      momentum += radius*delta*(axialMs+delta)*step;
    }
    return momentum;
  };
  const relativeMomentumError = (integrated(refined)-integrated(original))/integrated(original);
  assert.ok(Math.abs(relativeMomentumError)<.001);
  assert.ok(rmse('refined')<rmse('original'));
  return {comparison:'Velocity increase relative to the increase at 0.4R in Figure 5(a)',
    rows,originalRmse:rmse('original'),refinedRmse:rmse('refined'),relativeMomentumError};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-low-advance-wake-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const reference = read(path.join(repo,referencePath));
  for (const [file,hash] of Object.entries(reference.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),hash,'Stale installation evidence: '+file);
  }
  const {files} = trainerResearchInputs(directory);
  const profileCheck = checkProfile();
  const cases = await withTrainerRuntime('trainer-low-advance-',patches,async runtime=>{
    return Promise.all(reference.cases.filter(c=>c.runs.every(run=>run.reason==='Uncommanded liftoff before rotation.')).map(async c=>{
      const runs = await Promise.all(c.runs.map(old=>new Promise((resolve,reject)=>{
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id:c.id,
          powerLimitW:old.powerLimitW,integration:old.integration,old}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Wake case worker exited '+code)));
      })));
      const [a,b] = runs;
      const clearanceDeltaM = a.clearanceDistanceM===null || b.clearanceDistanceM===null?null:
        Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
      const refinement = {classificationAgrees:a.reason===b.reason && a.accepted===b.accepted,
        clearanceDeltaM,clearanceLimitM:reference.limits.clearanceDistanceM,
        clearanceConverged:clearanceDeltaM===null?null:clearanceDeltaM<=reference.limits.clearanceDistanceM};
      return {id:c.id,runs,refinement};
    }));
  });
  assert.equal(cases.length,3);
  const sources = [referencePath,'simulation/runtime/trainer-propwash-profile.js',
    'simulation/trainer-low-advance-wake.runtime.patch','scripts/verify-trainer-low-advance-wake.mjs'];
  const report = {schemaVersion:1,trainerValidated:false,problem4Closed:false,model:LOW_ADVANCE_WAKE,profileCheck,cases,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
