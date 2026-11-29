import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

import {stageBenchPower} from './stage-trainer-bench-power.mjs';
import {benchOperatingPoint,createPackLimit,packAtTerminalPower} from '../simulation/trainer-bench-power.mjs';

const baselinePath='docs/trainer-350w-obstacle-verification.json';
const installationPath='docs/trainer-350w-installed-power.json';
const powerPath='docs/trainer-350w-power-coverage.json';
const centerlinePath='docs/trainer-350w-centerline-verification.json';
const reportPath='docs/trainer-350w-bench-power-replays.json';
const blend={speedMs:.5,electricalW:20};
const clearanceDistanceToleranceM=.05;
const observationEndS=14;
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

// Locate the crossing within the recorded interval using the same pose
// interpolation as the swept geometry check.
function locateCrossing(before,after,interpolateSiteState,hasCrossed){
  assert.ok(!hasCrossed(before.state)&&hasCrossed(after.state));
  let lo=0,hi=1;
  for(let i=0;i<40;i++){
    const f=(lo+hi)/2;
    if(hasCrossed(interpolateSiteState(before.state,after.state,f)))hi=f;
    else lo=f;
  }
  const state=interpolateSiteState(before.state,after.state,hi);
  return {timeS:state.timeS,distanceM:state.positionWorldM[0]};
}

async function runReplay({runtime,files,previous,centerlineGuidance,benchPower}){
  const imported=await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance',
    'flight-site','flight-actuators','rigid-body'].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},
    {ACTUATOR_LIMITS},{airRelativeVelocityBody}]=imported;
  const {mode,step,schedule}=previous;
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const installation=readRepo('simulation/data/trainer-installation-v1.json');
  const model=createCalmClimb(bench,{
    powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,
    benchPower,stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...installation,swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,11);
  assert.equal(model.mission.planeHeightM,15);
  // Keep recording beyond the height hold so the tail can pass the obstacle's far face.
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS:step*5,stopAfter:'clearance',observationEndS});
  const {baseline,trace,clearanceEvent,envelope}=run;
  const prop=model.takeoff.propulsion;
  assert.equal(prop.powerLimitW,350);
  assert.equal(prop.deliveredPowerLimitW,325);
  if(baseline.rotation)assert.ok(baseline.rotation.airspeedMs>=11);
  const loaded=trace.filter(row=>row.propulsion?.benchWeight>0);
  assert.ok(loaded.some(row=>row.propulsion.benchWeight>1-1e-10));
  for(const row of trace){
    const p=row.propulsion;
    assert.ok(p.battery&&p.electricalPowerW<=325+1e-9&&p.battery.voltageV>=13.2-1e-9&&p.battery.currentA<=40);
    assert.ok(Math.abs(p.battery.terminalW-p.electricalPowerW-5)<1e-9);
    assert.ok(Math.abs(p.shaftTorqueNm*p.rpm*Math.PI/30-p.shaftPowerW)<1e-8);
    assert.ok(p.diskPowerW<=p.shaftPowerW&&Math.abs(p.diskPowerResidualW)<1e-8);
  }
  const peakPower=Math.max(...trace.map(row=>row.propulsion.electricalPowerW));
  assert.equal(peakPower,325);
  for(let i=1;i<trace.length;i++)assert.ok(trace[i].energyWh>trace[i-1].energyWh);
  for(let i=1;i<trace.length;i++){
    const row=trace[i],prior=trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
    if(row.command.commandPhase!=='accelerate'){
      const [u,v,w]=airRelativeVelocityBody(prior.state,model.takeoff.environment.windWorldMs);
      const feedback=12*Math.atan2(v,Math.hypot(u,w));
      assert.equal(row.command.betaFeedbackRadS2,Math.max(-.35,Math.min(.35,feedback)));
      assert.equal(row.command.noseSteeringTargetRad,0);
    }
  }
  const site=createFlightSite();
  const assessment=assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const [obstacle]=site.obstacles,[passage]=assessment.passages;
  const geometry=prepareCollisionGeometry(envelope);
  const obstacleTopM=-obstacle.minWorldM[2];
  const [nearM,farM]=[obstacle.minWorldM[0]-site.contactMarginM,obstacle.maxWorldM[0]+site.contactMarginM];
  const overhead=assessment.samples.filter(s=>s.bounds.max[0]>=nearM&&s.bounds.min[0]<=farM);
  const entryIndex=assessment.samples.findIndex(s=>s.bounds.max[0]>=nearM);
  const needsSitePose=state=>checkSitePose(geometry,site,state);
  const obstacleEntry=entryIndex>0?locateCrossing(trace[entryIndex-1],trace[entryIndex],interpolateSiteState,
    state=>needsSitePose(state).bounds.max[0]>=nearM):null;
  const passIndex=passage.passed?trace.findIndex(row=>row.timeS===passage.timeBracketS[1]):-1;
  const obstaclePassage=passIndex>0?locateCrossing(trace[passIndex-1],trace[passIndex],interpolateSiteState,
    state=>needsSitePose(state).bounds.min[0]>farM):null;
  const crossingIndex=clearanceEvent?trace.findIndex(row=>row.timeS===clearanceEvent.timeBracketS[1]):-1;
  const betweenSamples=crossingIndex>0?locateCrossing(trace[crossingIndex-1],trace[crossingIndex],interpolateSiteState,
    state=>aircraftClearance(envelope,state,model.mission.planeHeightM).cleared):null;
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const sampleOverheadMarginM=overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM-obstacleTopM)):null;
  const fullBand=loaded.filter(r=>r.propulsion.benchWeight>=1-1e-10&&r.propulsion.electricalPowerW>=325-1e-8);
  assert.ok(fullBand.length);
  const rpmBand=fullBand.map(r=>r.propulsion.rpm);
  const result={mode,step,airStepS:step*5,schedule,rotation:baseline.rotation,takeoff:baseline.ok,
    liftoff:baseline.liftoff,rotationEstablished:baseline.rotationEstablished,initialClimb:run.sustained,
    benchSampleCount:loaded.length,fullBenchAtCapRpm:[Math.min(...rpmBand),Math.max(...rpmBand)],
    peakPowerW:peakPower,minimumBatteryVoltageV:Math.min(...trace.map(row=>row.propulsion.battery.voltageV)),
    peakBatteryCurrentA:Math.max(...trace.map(row=>row.propulsion.battery.currentA)),
    baseline:{clearanceDistanceM:previous.clearanceEvent.positionWorldM[0],obstaclePassageDistanceM:previous.obstaclePassage.distanceM,
      terminalEnergyWh:previous.energyWh,terminalTimeS:previous.terminalTimeS},
    holdS,requiredHoldS:model.mission.clearanceHoldS,clearanceEvent,betweenSamples,fullyCalibrated:run.fullyCalibrated,
    missionOk:run.ok,missionReason:run.reason,terminalTimeS:run.state.timeS,terminalPositionWorldM:run.state.positionWorldM,
    terminalMinimumHeightM:run.clearance.minimumHeightM,siteStatus:assessment.status,siteOk:assessment.ok,
    siteFailure:assessment.failure,runwayEnd:assessment.endPassage,obstacle,obstaclePassage,obstacleEntry,
    obstacleExitBracketS:passage.timeBracketS,sampleOverheadMarginM,minimumLateralMarginM:assessment.minimumLateralMarginM,
    storedEnergyWh:run.energyWh,stop:{phase:trace.at(-1).phase,airspeedMs:trace.at(-1).airspeedMs,headingDeg:trace.at(-1).headingDeg??null}};
  result.passed=run.ok&&run.fullyCalibrated&&run.clearance.cleared&&holdS>=model.mission.clearanceHoldS-1e-8&&
    assessment.ok&&obstaclePassage!==null;
  console.log(JSON.stringify({mode,step,schedule,passed:result.passed,reason:run.reason,siteStatus:assessment.status,
    siteFailure:assessment.failure,takeoff:result.takeoff,stop:result.stop,recordedClearanceM:clearanceEvent?.positionWorldM[0],betweenSamples,
    obstaclePassage,sampleOverheadMarginM}));
  return result;
}

function preflight(benchPower,installed){
  const pack=createPackLimit(benchPower.pack,benchPower.limits,350,5);
  assert.equal(pack.motorLimitW,325);
  const max=packAtTerminalPower(pack,330);
  assert.deepEqual([max.voltageV,max.currentA,max.lossW,max.storedW],[13.2,25,50,380]);
  const first=installed.runs[0].samples[0];
  const p=benchOperatingPoint(benchPower.table,blend,first.axialMs,325,1.225,.3048);
  const expected=first.packCases.find(c=>c.id==='more-sag').point;
  assert.equal(p.weight,1);
  for(const key of ['rpm','thrustN','shaftPowerW'])assert.ok(Math.abs(p[key]-expected[key])<1e-7);
  assert.equal(benchOperatingPoint(benchPower.table,blend,5,325,1.225,.3048),null);
  assert.equal(benchOperatingPoint(benchPower.table,blend,15,325,1.225,.3048),null);
  assert.equal(benchOperatingPoint(benchPower.table,blend,6,105,1.225,.3048),null);
  assert.ok(benchOperatingPoint(benchPower.table,blend,5.25,325,1.225,.3048).weight<1);
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const baseline=readRepo(baselinePath),installed=readRepo(installationPath),power=readRepo(powerPath),centerline=readRepo(centerlinePath);
  const hashes={...baseline.sourceSha256,...installed.sourceSha256};
  for(const [file,digest] of Object.entries(hashes))assert.equal(fileHash(path.join(repo,file)),digest,'Stale replay evidence: '+file);
  const sources=new Set([...Object.keys(hashes),baselinePath,installationPath,powerPath,centerlinePath,
    'scripts/verify-trainer-350w-bench-power.mjs','scripts/stage-trainer-bench-power.mjs','simulation/trainer-bench-power.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  assert.ok(baseline.passes);
  assert.equal(baseline.rotationTriggerMs,11);
  assert.equal(baseline.clearanceDistanceToleranceM,clearanceDistanceToleranceM);
  assert.equal(baseline.problem4Closed,false);
  assert.equal(installed.problem4Closed,false);
  const {files}=trainerResearchInputs(directory);
  const benchPower={table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,blend};
  preflight(benchPower,installed);
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const runs=await withTrainerRuntime('trainer-350w-bench-power-',patches,async runtime=>{
    stageBenchPower(runtime);
    return Promise.all(baseline.runs.map(previous=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,previous,centerlineGuidance,benchPower}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Bench power replay worker exited '+code));});
    })));
  });
  assert.equal(runs.length,8);
  const distanceDelta=(a,b)=>a==null||b==null?null:Math.abs(a-b);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    const recordedDistanceDeltaM=distanceDelta(a.clearanceEvent?.positionWorldM[0],b.clearanceEvent?.positionWorldM[0]);
    const crossingDistanceDeltaM=distanceDelta(a.betweenSamples?.distanceM,b.betweenSamples?.distanceM);
    const obstaclePassageDistanceDeltaM=distanceDelta(a.obstaclePassage?.distanceM,b.obstaclePassage?.distanceM);
    const passes=[recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM]
      .every(distance=>distance!==null&&distance<=clearanceDistanceToleranceM);
    return {mode:a.mode,schedule:a.schedule,recordedDistanceDeltaM,crossingDistanceDeltaM,obstaclePassageDistanceDeltaM,passes};
  });
  assert.equal(comparisons.length,4);
  const passes=runs.every(run=>run.passed)&&comparisons.every(pair=>pair.passes);
  const report={schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,rotationTriggerMs:11,clearanceDistanceToleranceM,observationEndS,
    scope:'Calm-air nose-wheel departure. Isolated propeller bench curve applied only inside its speed and electrical support, with smooth edge transitions. Higher-sag resistance and source voltage are assumptions. Stored energy includes battery internal loss.',
    benchPower:{pack:benchPower.pack,minimumVoltageV:benchPower.limits.minimumVoltageV,currentLimitA:benchPower.limits.currentLimitA,blend},
    trainerValidated:false,problem4Closed:false,passes,runs,comparisons,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
