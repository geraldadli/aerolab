import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {TAIL_SWIRL_EVIDENCE,tailSwirlSectionChange} from '../simulation/runtime/trainer-tail-swirl.js';

const originalPath = 'docs/trainer-installation-verification.json';
const wingReports = ['docs/trainer-wing-swirl-reduced-strength.json','docs/trainer-wing-swirl-verification.json'];
const tailPolarPath = 'simulation/data/trainer-tail-swirl-polar-v1.json';
const generatorPath = 'simulation/generate_trainer_tail_swirl_polar.py';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch'];
const degrees = 180/Math.PI;

function sectionChecks(table) {
  const surface = {liftSlopePerRad:4.2,inducedDragFactor:.1,profileDrag:.02};
  const input = {table,surface,axialOnly:[12,0,0],areaM2:.01,chordM:.13,incidenceDeg:0,rho:1.225,
    viscosity:1.8e-5,factors:[1,1],vertical:false};
  const evaluate = (spin,vertical=false)=>tailSwirlSectionChange({...input,spin,vertical}).force;
  assert.ok(evaluate([0,0,0]).every(value=>value===0));
  const [axial,,normal] = evaluate([0,0,1]);
  const [axialReversed,,normalReversed] = evaluate([0,0,-1]);
  assert.ok(normal<0 && normalReversed>0);
  assert.ok(Math.abs(normal+normalReversed)<1e-5 && Math.abs(axial-axialReversed)<1e-5);
  assert.deepEqual(evaluate([0,1,0],true),[axial,normal,0]);
  assert.ok(evaluate([0,1,0]).every(value=>value===0));
  assert.ok(evaluate([0,0,1],true).every(value=>value===0));
  return {zeroSwirlAddsNoLoad:true,flippingSwirlFlipsNormalForce:true,correctHorizontalAndVerticalForceAxes:true};
}

async function runCase({runtime,files,id,old,variations}) {
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [
    {createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},
    {airRelativeVelocityBody,bodyToWorld,eulerFromQuaternion},{calibratedAirLoads},{propulsionLoads},
    {wheelContactLoads},{assessFlightSite,createFlightSite},{ACTUATOR_LIMITS},
  ] = await Promise.all(['trainer-3d','calibrated-ground','calm-climb','rigid-body','calibrated-air',
    'trainer-propulsion','wheel-contact','flight-site','flight-actuators'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const installationTable = {...read(path.join(repo,'simulation/data/trainer-installation-v1.json')),
    swirlPolar:read(path.join(repo,'simulation/data/trainer-swirl-polar-v1.json')),tailSwirlPolar:read(path.join(repo,tailPolarPath))};
  const settings = {stabilizeClimbLimit:true,powerLimitW:old.powerLimitW,
    groundEffectTable:read(path.join(repo,'simulation/data/trainer-ground-effect-v1.json')),installationTable};
  const baseOptions = {tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section'};

  function loads(model,state,controls) {
    const {environment,propulsion} = model.takeoff;
    const air = calibratedAirLoads(bench.air,state,environment,controls);
    const prop = propulsionLoads(propulsion,state,environment,controls.throttle);
    const up = force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    const [forward,right,down] = airRelativeVelocityBody(state,environment.windWorldMs);
    return {timeS:state.timeS,distanceM:state.positionWorldM[0],airspeedMs:air.airspeedMs,
      sideslipDeg:Math.atan2(right,Math.hypot(forward,down))*degrees,
      yawRateDegS:state.angularVelocityBodyRadS[2]*degrees,
      pitchDeg:eulerFromQuaternion(state.orientationBodyToWorld)[1]*degrees,
      pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,
      netUpN:up(air.forceBodyN)+up(prop.forceBodyN)-bench.body.massKg*bench.gravityMs2,
      pitchMomentNm:air.momentBodyNm[1]+prop.momentBodyNm[1],thrustN:prop.thrustN,controls,
      wheels:wheelContactLoads(bench.gearProfile.gear,state).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM})),
      tail:air.installation?.tailSwirl??null};
  }

  function pairedLoads(reference,model,state,controls) {
    const before = loads(reference,state,controls), after = loads(model,state,controls);
    const upN = after.netUpN-before.netUpN, pitchNm = after.pitchMomentNm-before.pitchMomentNm;
    assert.equal(before.thrustN,after.thrustN);
    const {horizontalTail,verticalTail,swirlPowerW,availablePowerW} = after.tail;
    assert.ok(swirlPowerW<=availablePowerW+1e-9);
    assert.ok(Math.abs(upN-horizontalTail.upN-verticalTail.upN)<1e-9);
    assert.ok(Math.abs(pitchNm-horizontalTail.pitchNm-verticalTail.pitchNm)<1e-9);
    return {before,after,delta:{upN,pitchNm}};
  }

  function trajectory(model) {
    const run = runCalmClimb(model,{observationEndS:15,...old.integration});
    const site = assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
    const last = run.trace.at(-1);
    const saturated = run.trace.some(row=>Object.values(row.actuatorStatus?.saturated??{}).some(Boolean));
    const ratesOk = run.trace.every((row,i)=>Object.entries(ACTUATOR_LIMITS).every(([key,limit])=>{
      const value = row.actuators[key], previous = run.trace[i-1];
      return Number.isFinite(value)&&value>=limit.min&&value<=limit.max&&
        (!previous||Math.abs(value-previous.actuators[key])<=limit.rate*(row.timeS-previous.timeS)+1e-8);
    }));
    const terminal = loads(model,run.state,run.actuators);
    const {rotation,liftoff,events} = run.baseline;
    if (run.reason==='Uncommanded liftoff before rotation.') {
      assert.equal(rotation,null);
      assert.equal(liftoff,null);
      assert.ok(terminal.airspeedMs<11);
      assert.ok(terminal.wheels.every(c=>c.gapM>0&&c.normalN===0));
    }
    assert.ok(ratesOk);
    return {run,result:{reason:run.reason,accepted:run.ok&&run.fullyCalibrated&&site.ok&&!saturated&&ratesOk&&run.state.timeS>=15-1e-8,
      site:site.status,saturated,ratesOk,rotation,liftoff,clearanceDistanceM:run.clearanceEvent?.positionWorldM[0]??null,
      lastRecorded:{timeS:last.timeS,phase:last.phase,airspeedMs:last.airspeedMs,pitchDeg:last.pitchDeg},
      terminal,separationEvents:events.filter(event=>event.type==='separation').slice(-3)}};
  }

  return variations.map(({fraction,archivedWing})=>{
    const options = {...baseOptions,swirlTorqueFraction:fraction};
    const reference = createCalmClimb(bench,{...settings,installationOptions:options});
    const model = createCalmClimb(bench,{...settings,installationOptions:{...options,tailSwirl:true}});
    const horizontal = createCalmClimb(bench,{...settings,installationOptions:{...options,tailSwirl:'horizontal-only'}});
    assert.equal(reference.takeoff.controller.rotationSpeedMs,11);
    assert.deepEqual(reference.takeoff.controller,horizontal.takeoff.controller);
    assert.equal(model.takeoff.controller.rotationSpeedMs,11);
    assert.deepEqual(reference.takeoff.controller,model.takeoff.controller);
    const atOriginalState = pairedLoads(reference,model,old.terminal,old.terminalLoad.controls);
    assert.ok(Math.abs(atOriginalState.before.netUpN-archivedWing.oldState.section.netUpN)<1e-9);
    const wing = trajectory(reference);
    assert.equal(wing.result.reason,archivedWing.reason);
    assert.ok(Math.abs(wing.result.terminal.airspeedMs-archivedWing.terminal.airspeedMs)<1e-9);
    const tail = trajectory(model);
    const isolated = trajectory(horizontal);
    assert.equal(isolated.result.terminal.tail.verticalTail.strips.length,0);
    const atTerminalState = pairedLoads(reference,model,tail.run.state,tail.run.actuators);
    const atGroundRoll = [3,5,7,8.5].flatMap(target=>{
      const row = tail.run.trace.find(entry=>entry.phase==='accelerate'&&entry.airspeedMs>=target);
      return row?[{targetSpeedMs:target,loads:pairedLoads(reference,model,row.state,row.actuators)}]:[];
    });
    const shift = {terminalSpeedMs:tail.result.terminal.airspeedMs-wing.result.terminal.airspeedMs,
      terminalPitchDeg:tail.result.terminal.pitchDeg-wing.result.terminal.pitchDeg,
      terminalPitchRateDegS:tail.result.terminal.pitchRateDegS-wing.result.terminal.pitchRateDegS};
    console.log(JSON.stringify({id,step:old.integration.maxSubstepS,fraction,reason:tail.result.reason,
      terminalSpeedMs:tail.result.terminal.airspeedMs,shift,originalPitchMomentNm:atOriginalState.delta.pitchNm,
      originalVerticalTailYawNm:atOriginalState.after.tail.verticalTail.yawNm,
      horizontalOnly:{reason:isolated.result.reason,terminalSpeedMs:isolated.result.terminal.airspeedMs}}));
    return {fraction,integration:old.integration,rotationTriggerMs:11,wingOnly:wing.result,
      wingAndTail:tail.result,horizontalTailOnly:isolated.result,atOriginalState,atTerminalState,atGroundRoll,shift};
  });
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-tail-swirl-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Provide the archived trainer span-search directory.');
  const old = read(path.join(repo,originalPath));
  const reports = wingReports.map(file=>read(path.join(repo,file)));
  for (const source of [old,...reports]) for (const [file,digest] of Object.entries(source.sourceSha256)) {
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale trainer evidence: '+file);
  }
  assert.deepEqual(reports.map(report=>report.swirlTorqueFraction),[.54,1]);
  const polar = read(path.join(repo,tailPolarPath));
  assert.equal(polar.generatorSha256,fileHash(path.join(repo,generatorPath)));
  const checks = sectionChecks(polar);
  const {files} = trainerResearchInputs(directory);
  const clearanceLimitM = old.limits.clearanceDistanceM;
  assert.equal(clearanceLimitM,.05);

  const cases = await withTrainerRuntime('trainer-tail-swirl-',patches,async runtime=>
    Promise.all(reports[0].cases.map(async ({id})=>{
      const earlier = old.cases.find(row=>row.id===id);
      const steps = await Promise.all(earlier.runs.map((oldRun,i)=>new Promise((resolve,reject)=>{
        const variations = reports.map(report=>{
          const archivedWing = report.cases.find(row=>row.id===id).runs[i];
          assert.deepEqual(oldRun.integration,archivedWing.integration);
          return {fraction:report.swirlTorqueFraction,archivedWing};
        });
        const worker = new Worker(new URL(import.meta.url),{workerData:{runtime,files,id,old:oldRun,variations}});
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>code!==0&&reject(new Error('Tail swirl worker exited '+code)));
      })));
      return {id,variations:steps[0].map((a,i)=>{
        const b = steps[1][i];
        const [coarse,fine] = [a,b].map(row=>row.wingAndTail);
        const clearanceDeltaM = coarse.clearanceDistanceM===null||fine.clearanceDistanceM===null?null:
          Math.abs(coarse.clearanceDistanceM-fine.clearanceDistanceM);
        return {fraction:a.fraction,runs:[a,b],comparison:{
          classificationAgrees:coarse.reason===fine.reason&&coarse.accepted===fine.accepted,
          terminalSpeedDeltaMs:Math.abs(coarse.terminal.airspeedMs-fine.terminal.airspeedMs),
          terminalPitchDeltaDeg:Math.abs(coarse.terminal.pitchDeg-fine.terminal.pitchDeg),
          clearanceDeltaM,clearanceLimitM,clearanceWithinLimit:clearanceDeltaM===null?null:clearanceDeltaM<=clearanceLimitM,
          horizontalOnlyClassificationAgrees:a.horizontalTailOnly.reason===b.horizontalTailOnly.reason &&
            a.horizontalTailOnly.accepted===b.horizontalTailOnly.accepted,
          horizontalOnlySpeedDeltaMs:Math.abs(a.horizontalTailOnly.terminal.airspeedMs-b.horizontalTailOnly.terminal.airspeedMs)}};
      })};
    })));
  assert.equal(cases.length,3);
  const inputs = [originalPath,...wingReports,tailPolarPath,generatorPath,'simulation/runtime/trainer-tail-swirl.js',
    'simulation/trainer-tail-swirl.runtime.patch','scripts/verify-trainer-tail-swirl.mjs'];
  const report = {schemaVersion:1,trainerValidated:false,problem4Closed:false,model:TAIL_SWIRL_EVIDENCE,checks,
    rotorSpinFractions:reports.map(report=>report.swirlTorqueFraction),cases,
    sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
}

if (isMainThread) await main();
else parentPort.postMessage(await runCase(workerData));
