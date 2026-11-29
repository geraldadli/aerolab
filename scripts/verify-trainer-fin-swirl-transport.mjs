import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {FIN_WAKE_EVIDENCE,finTransportScales} from '../simulation/runtime/trainer-fin-swirl-transport.js';

const reference = 'docs/trainer-tail-swirl-verification.json';
const finAudit = 'docs/trainer-fin-swirl-audit.json';
const installation = 'simulation/data/trainer-installation-v1.json';
const wingPolar = 'simulation/data/trainer-swirl-polar-v1.json';
const tailPolar = 'simulation/data/trainer-tail-swirl-polar-v1.json';
const groundTable = 'simulation/data/trainer-ground-effect-v1.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const readRepo = file=>read(path.join(repo,file));
const modes = ['advancing','static'];
const deg = 180/Math.PI;

function summarize(air,model) {
  const info = air.installation?.tailSwirl;
  if (!info) return null;
  const {verticalTail:fin,horizontalTail:tail,finTransport} = info;
  const finArea = model.environment.installation.table.surfaces.verticalTail.areaM2;
  const immersedArea = fin.strips.reduce((sum,strip)=>sum+(strip.areaM2??0),0);
  if (finTransport) {
    const allowedTorqueNm = info.transferredTorqueNm;
    assert.ok(finTransport.transferredTorqueNm<=allowedTorqueNm+1e-9);
    assert.ok(finTransport.swirlPowerW<=finTransport.availablePowerW+1e-9);
    assert.ok(finTransport.achievedPeakSpeedRatio<=finTransport.peakSpeedRatio+1e-12);
  }
  return {finYawNm:fin.yawNm,finSideN:fin.sideN,tailPitchNm:tail.pitchNm+fin.pitchNm,finTransport,
    peakTangentialMs:Math.max(0,...fin.strips.map(s=>s.crossflowMs)),
    peakSidewaysMs:finTransport?Math.max(0,...fin.strips.map(s=>Math.abs(s.sidewaysSwirlMs))):null,
    meanSidewaysMs:finTransport&&immersedArea?fin.strips.reduce((sum,s)=>sum+s.sidewaysSwirlMs*s.areaM2,0)/immersedArea:null,
    immersedAreaFraction:finTransport?immersedArea/finArea:null,
    stripsOutsideAxialWake:finTransport?fin.strips.filter(s=>!s.hasAxialWake).length:null,
    outsideSectionTable:fin.strips.filter(s=>s.outsideTable).length};
}

async function runCase({runtime,files,id,powerLimitW,benchmarks}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{runCalmTakeoff},
    {calibratedAirLoads},{airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},
    {ACTUATOR_LIMITS},{assessFlightSite,createFlightSite}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-climb','calm-takeoff','calibrated-air',
      'rigid-body','wheel-contact','flight-actuators','flight-site'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const settings = {stabilizeClimbLimit:true,powerLimitW,groundEffectTable:readRepo(groundTable),
    installationTable:{...readRepo(installation),swirlPolar:readRepo(wingPolar),tailSwirlPolar:readRepo(tailPolar)}};
  const installationOptions = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',tailSwirl:true};
  const build = (fraction,mode)=>createCalmClimb(bench,{...settings,installationOptions:{...installationOptions,
    swirlTorqueFraction:fraction,...(mode?{finSwirlTransport:mode}:{})}});
  const integration = benchmarks[0].run.integration;
  const fixedStateComparisons = [];
  if (id==='combined' && integration.maxSubstepS===.0005) {
    const unchanged = build(.54,null).takeoff;
    const baseline = runCalmTakeoff(unchanged,{maxSubstepS:.0005,maxTimeS:1.52});
    const audit = readRepo(finAudit);
    for (const {targetSpeedMs,airspeedMs,reduced} of audit.replay.snapshots) {
      const row = baseline.trace.find(row=>row.airspeedMs>=targetSpeedMs);
      assert.ok(row);
      assert.ok(Math.abs(row.airspeedMs-airspeedMs)<1e-9);
      for (const {fraction} of benchmarks) {
        const [before,...others] = [null,...modes,'static-decay-only'].map(mode=>{
          const model = build(fraction,mode).takeoff;
          const air = calibratedAirLoads(bench.air,row.state,model.environment,row.actuators);
          return {mode:mode??'unchanged',...summarize(air,model)};
        });
        if (fraction===.54) assert.ok(Math.abs(before.finYawNm-reduced.yawNm)<1e-9);
        fixedStateComparisons.push({targetSpeedMs,airspeedMs,fraction,before,others});
      }
    }
  }

  const variations = benchmarks.map(({fraction,run:prior})=>{
    const runMode = mode=>{
      const model = build(fraction,mode);
      const takeoff = model.takeoff;
      assert.equal(takeoff.controller.rotationSpeedMs,11);
      const run = runCalmClimb(model,{...integration,observationEndS:15});
      const {rotation,liftoff,events} = run.baseline;
      const [forward,right,down] = airRelativeVelocityBody(run.state,takeoff.environment.windWorldMs);
      const speedMs = Math.hypot(forward,right,down);
      const wheels = wheelContactLoads(bench.gearProfile.gear,run.state).contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}));
      const allWheelsClear = wheels.every(w=>w.normalN===0&&w.gapM>0);
      const earlySeparation = run.reason==='Uncommanded liftoff before rotation.';
      if (earlySeparation) assert.ok(speedMs<11 && rotation===null && allWheelsClear);
      const relevant = run.trace.filter(row=>row.phase==='accelerate');
      const groundRoll = [3,5,7].flatMap(targetSpeedMs=>{
        const row = relevant.find(r=>r.airspeedMs>=targetSpeedMs);
        return row?[{targetSpeedMs,airspeedMs:row.airspeedMs,...summarize(row.air,takeoff)}]:[];
      });
      const saturation = [...new Set(run.trace.flatMap(row=>Object.entries(row.actuatorStatus?.saturated??{})
        .filter(([,limited])=>limited).map(([key])=>key)))];
      assert.ok(run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
        const value = row.actuators[key], previous = run.trace[i-1];
        return Number.isFinite(value)&&value>=limit.min&&value<=limit.max&&(!previous||
          Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
      })));
      const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
      const terminal = {timeS:run.state.timeS,speedMs,pitchDeg:eulerFromQuaternion(run.state.orientationBodyToWorld)[1]*deg,
        sideslipDeg:Math.atan2(right,Math.hypot(forward,down))*deg,yawRateDegS:run.state.angularVelocityBodyRadS[2]*deg,
        wheels,allWheelsClear,actuators:run.actuators,
        ...summarize(calibratedAirLoads(bench.air,run.state,takeoff.environment,run.actuators),takeoff)};
      const result = {mode,reason:run.reason,earlySeparation,rotation,liftoff,site:site.status,saturation,terminal,
        clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
        separationEvents:events.filter(event=>event.type==='separation').slice(-3),groundRoll};
      console.log(JSON.stringify({id,step:integration.maxSubstepS,fraction,mode,reason:run.reason,speedMs,
        yawNm:terminal.finYawNm,rotation:rotation?.airspeedMs}));
      return result;
    };
    const previous = {reason:prior.wingAndTail.reason,speedMs:prior.wingAndTail.terminal.airspeedMs};
    return {fraction,previous,modes:modes.map(runMode)};
  });
  return {integration,variations,fixedStateComparisons};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-fin-swirl-transport-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const previous = readRepo(reference), audit = readRepo(finAudit);
  for (const source of [previous,audit]) for (const [file,digest] of Object.entries(source.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale swirl evidence: '+file);
  }
  assert.equal(audit.replay.rotationTriggerMs,11);
  assert.equal(previous.problem4Closed,false);
  assert.deepEqual(finTransportScales('static',2),{peakSpeedRatio:1,radiusRatio:1});
  assert.deepEqual(finTransportScales('advancing',3),{peakSpeedRatio:.9199999999999999,radiusRatio:1});
  const {files} = trainerResearchInputs(directory);
  const cases = await withTrainerRuntime('trainer-fin-swirl-',patches,async runtime=>
    Promise.all(previous.cases.map(async ({id,variations})=>{
      const powerLimitW = id==='combined-350w'?350:450;
      const steps = await Promise.all([0,1].map(i=>new Promise((resolve,reject)=>{
        const benchmarks = variations.map(({fraction,runs})=>({fraction,run:runs[i]}));
        for (const v of benchmarks) assert.deepEqual(v.run.integration,benchmarks[0].run.integration);
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,powerLimitW,benchmarks}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Fin transport worker exited '+code)));
      })));
      const comparisons = steps[0].variations.flatMap((coarse,index)=>coarse.modes.map((a,j)=>{
        const b = steps[1].variations[index].modes[j];
        const clearanceDeltaM = a.clearanceDistanceM===null||b.clearanceDistanceM===null?null:
          Math.abs(a.clearanceDistanceM-b.clearanceDistanceM);
        return {fraction:coarse.fraction,mode:a.mode,classificationAgrees:a.reason===b.reason&&a.earlySeparation===b.earlySeparation,
          speedDeltaMs:Math.abs(a.terminal.speedMs-b.terminal.speedMs),clearanceDeltaM,clearanceLimitM:.05,
          clearanceWithinLimit:clearanceDeltaM===null?null:clearanceDeltaM<=.05};
      }));
      return {id,powerLimitW,steps,comparisons};
    })));
  assert.equal(cases.flatMap(c=>c.comparisons).length,12);
  const pointers = [reference,finAudit,installation,wingPolar,tailPolar,groundTable,
    'scripts/verify-trainer-fin-swirl-transport.mjs','scripts/stage-trainer-research.mjs',
    'simulation/runtime/trainer-fin-swirl-transport.js',...patches.map(file=>'simulation/'+file)];
  const report = {schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,
    wakeEvidence:FIN_WAKE_EVIDENCE,cases,sourceSha256:Object.fromEntries(pointers.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
