import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageCenterlineSteering,steeringProfile} from './stage-trainer-centerline-steering.mjs';

const referencePath='docs/trainer-350w-initial-climb-verification.json';
const inputs={
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch'];
const readRepo=file=>read(path.join(repo,file));
const degrees=180/Math.PI;
const feedback={gainPerS2:12,maxYawAccelerationRadS2:.35};

const guidance={minSpeedMs:3,minLookaheadM:2.5,lookaheadS:.45,lateralPredictionS:.4,
  maxHeadingDeg:8,headingGainPerS:3,rateGainPerS:7,maxDesiredRHat:.005,maxYawAccelerationRadS2:.8};

// Stage the guidance only in the experiment. The original yaw, pitch and throttle
// controllers take over at rotation and the wheel model still uses fixed gear.
function stageCenterline(runtime){
  const file=path.join(runtime,'calm-takeoff.js');
  let source=readFileSync(file,'utf8');
  function replace(before,after){
    assert.equal(source.split(before).length,2,'Centerline insertion point changed: '+before);
    source=source.replace(before,after);
  }
  replace("'pitchRateTaper'].includes(key)","'pitchRateTaper','centerlineGuidance'].includes(key)");
  replace('pitchRateTaper=false}=options;', 'pitchRateTaper=false,centerlineGuidance=null}=options;');
  replace('pitchHandoffMode,pitchRateTaper,','pitchHandoffMode,pitchRateTaper,centerlineGuidance,');
  replace('  const acceleration=[-c.rollAttitudeGain',`  const line=c.centerlineGuidance;
  let centerline=null;
  let yawAcceleration=-c.yawAttitudeGain*yaw-c.yawRateGain*w[2]+betaFeedbackRadS2;
  if(line&&phase==='accelerate'&&v.speed>=line.minSpeedMs){
    const crossTrackM=state.positionWorldM[1];
    const lateralMs=state.velocityWorldMs[1];
    const lookaheadM=line.minLookaheadM+line.lookaheadS*Math.max(0,state.velocityWorldMs[0]);
    const headingLimit=line.maxHeadingDeg*rad;
    const headingTargetRad=clamp(Math.atan2(-crossTrackM-line.lateralPredictionS*lateralMs,lookaheadM),-headingLimit,headingLimit);
    const yawRateLimit=2*v.speed/model.bench.air.trainer.data.model.spanM*line.maxDesiredRHat;
    const targetYawRateRadS=clamp(line.headingGainPerS*(headingTargetRad-yaw),-yawRateLimit,yawRateLimit);
    yawAcceleration=clamp(line.rateGainPerS*(targetYawRateRadS-w[2]),-line.maxYawAccelerationRadS2,line.maxYawAccelerationRadS2);
    centerline={crossTrackM,lateralMs,headingTargetDeg:headingTargetRad/rad,targetYawRateRadS,yawAcceleration};
  }
  const acceleration=[-c.rollAttitudeGain`);
  replace('-c.yawAttitudeGain*yaw-c.yawRateGain*w[2]+betaFeedbackRadS2];','yawAcceleration];');
  replace('return {requested,commandPhase:phase,betaFeedbackRadS2,','return {requested,commandPhase:phase,centerline,betaFeedbackRadS2,');
  writeFileSync(file,source);
}

async function runReplay({runtime,files,reference,centerlineGuidance}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{ACTUATOR_LIMITS},
    {airRelativeVelocityBody,eulerFromQuaternion},{wheelContactLoads},{propulsionLoads},
    {aircraftClearance},{assessFlightSite,createFlightSite}] = await Promise.all([
    'trainer-3d','calibrated-ground','calm-climb','flight-actuators','rigid-body','wheel-contact','trainer-propulsion',
    'aircraft-clearance','flight-site'].map(fly));
  const trainer=createTrainer3D(read(files[0]));
  const bench=createCalibratedGround(trainer,read(files[1]));
  const {mode,step,schedule}=reference;
  const pilot=centerlineGuidance?.noseWheel?'nose-wheel':centerlineGuidance?'rudder':'baseline';
  const model=createCalmClimb(bench,{powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,
    stabilizeClimbLimit:true,groundEffectTable:readRepo(inputs.groundEffect),
    installationTable:{...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode}});
  const {environment,propulsion,controller}=model.takeoff;
  assert.equal(controller.rotationSpeedMs,11);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS:step*5,stopAfter:'climb'});
  const {baseline,mission}=run;
  const separation=baseline.liftoff;
  const liftoffFrame=separation?run.trace.find(row=>row.timeS===separation.timeBracketS[1]):null;
  const recontacts=separation?baseline.events.filter(event=>event.type==='contact'&&
    event.timeBracketS[1]>separation.timeBracketS[1]):[];
  const takeoffStop=snapshot(baseline.state,baseline.actuators);
  if(baseline.ok){
    assert.ok(separation&&liftoffFrame);
    assert.equal(recontacts.length,0);
    assert.ok(takeoffStop.timeS-separation.timeBracketS[1]>=model.takeoff.mission.continuousAirborneS-1e-9);
    assert.ok(takeoffStop.cgHeightM>=model.takeoff.mission.cgHeightM);
    assert.ok(takeoffStop.wheels.every(w=>w.gapM>=model.takeoff.mission.wheelGapM));
    assert.ok(takeoffStop.climbRateMs>0);
  }
  let feedbackTicks=0,climbTicks=0,climbLimitedTicks=0;
  for(let i=1;i<run.trace.length;i++){
    const row=run.trace[i],prior=run.trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
    const steeringDeg=(row.noseSteeringRad??0)*degrees;
    const previousSteeringDeg=(prior.noseSteeringRad??0)*degrees;
    assert.ok(Math.abs(steeringDeg)<=steeringProfile.maxSteeringDeg+1e-8);
    assert.ok(Math.abs(steeringDeg-previousSteeringDeg)<=steeringProfile.steeringRateDegS*(row.timeS-prior.timeS)+1e-8);
    if(pilot!=='nose-wheel')assert.equal(steeringDeg,0);
    if(row.command?.commandPhase!=='accelerate')assert.equal(row.command.noseSteeringTargetRad,0);
    if(row.command?.commandPhase==='rotate'||row.command?.commandPhase==='airborne'){
      const [u,v,w]=airRelativeVelocityBody(prior.state,environment.windWorldMs);
      const expected=feedback.gainPerS2*Math.atan2(v,Math.hypot(u,w));
      assert.ok(Math.abs(row.command.betaFeedbackRadS2-Math.max(-.35,Math.min(.35,expected)))<1e-12);
      feedbackTicks++;
    }
    if(row.phase==='climb'){
      assert.equal(row.command.commandPhase,'airborne');
      climbTicks++;
      if(Object.values(row.actuatorStatus.saturated).some(Boolean))climbLimitedTicks++;
    }
  }
  const samples=run.trace.map(row=>snapshot(row.state,row.actuators,row.command,row.noseSteeringRad));
  const rollSamples=samples.filter(s=>baseline.rotation?s.timeS<=baseline.rotation.timeS:s.timeS<=takeoffStop.timeS);
  const rotationSample=baseline.rotation?samples.find(s=>s.timeS===baseline.rotation.timeS):null;
  const peak=(rows,key)=>Math.max(...rows.map(row=>Math.abs(row[key])));
  if(centerlineGuidance){
    assert.ok(rollSamples.some(s=>s.centerline));
    assert.ok(samples.every(s=>!s.centerline||s.commandPhase==='accelerate'));
    if(pilot==='nose-wheel')assert.ok(rollSamples.some(s=>s.noseSteeringDeg!==0&&s.wheels.find(w=>w.id==='nose').normalN>0));
  }else{
    assert.deepEqual(baseline.rotation,reference.rotation);
    assert.deepEqual(baseline.rotationEstablished,reference.rotationEstablished);
    assert.deepEqual(separation?.timeBracketS,reference.separation.timeBracketS);
    for(const key of ['crossTrackM','headingDeg','distanceM'])assert.equal(takeoffStop[key],reference.takeoffStop[key]);
    assert.equal(run.reason,reference.reason);
  }
  const site=assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok});
  const rejectedClimb=run.rejectedClimbState;
  const rejectedTakeoff=baseline.rejectedAirStage;
  const result={mode,step,airStepS:step*5,schedule,pilot,rotation:baseline.rotation,rotationEstablished:baseline.rotationEstablished,
    separation:separation?{...separation,sample:liftoffFrame?snapshot(liftoffFrame.state,liftoffFrame.actuators,liftoffFrame.command):null}:null,
    sustainedLiftoff:baseline.ok,takeoffReason:baseline.reason,takeoffStop,recontactCount:recontacts.length,
    initialClimb:run.ok,sustainedClimb:run.sustained,reason:run.reason,terminal:snapshot(run.state,run.actuators),
    rejectedTakeoff:rejectedTakeoff?{...snapshot(rejectedTakeoff.state,rejectedTakeoff.actuators),reason:rejectedTakeoff.reason}:null,
    rejectedClimb:rejectedClimb?{...snapshot(rejectedClimb.state,rejectedClimb.actuators),reason:rejectedClimb.reason}:null,
    rotationSample,peakRollCrossTrackM:peak(rollSamples,'crossTrackM'),peakCrossTrackM:peak(samples,'crossTrackM'),
    peakRudderDeg:Math.max(...samples.map(s=>Math.abs(s.controls.rudderDeg))),
    peakNoseSteeringDeg:peak(samples,'noseSteeringDeg'),
    minimumSampledLateralMarginM:site.minimumLateralMarginM,energyWh:run.energyWh,feedbackTicks,climbTicks,climbLimitedTicks,siteStatus:site.status,siteFailure:site.failure,
    throughClimbLimits:mission,takeoffLimits:model.takeoff.mission,samples};
  console.log(JSON.stringify({mode,step,schedule,pilot,rotation:!!baseline.rotationEstablished,
    liftoff:baseline.ok,climb:run.ok,reason:run.reason,rollCrossTrack:result.peakRollCrossTrackM,
    peakCrossTrack:result.peakCrossTrackM,rotationHeading:rotationSample?.headingDeg,
    takeoffY:takeoffStop.crossTrackM,siteFailure:site.failure?.boundary}));
  return result;

  function snapshot(state,controls,command=null,noseSteeringRad=0){
    const [u,v,w]=airRelativeVelocityBody(state,environment.windWorldMs);
    const [bankDeg,pitchDeg,headingDeg]=eulerFromQuaternion(state.orientationBodyToWorld).map(a=>a*degrees);
    const [distanceM,crossTrackM,downM]=state.positionWorldM;
    const [forwardMs,sideMs,downMs]=state.velocityWorldMs;
    const speedMs=Math.hypot(u,v,w);
    return {timeS:state.timeS,distanceM,crossTrackM,cgHeightM:-downM,
      lowestPointM:aircraftClearance(model.envelope,state,0).minimumHeightM,
      speedMs,bankDeg,pitchDeg,headingDeg,betaDeg:Math.atan2(v,Math.hypot(u,w))*degrees,
      lateralSpeedMs:sideMs,centerline:command?.centerline??null,noseSteeringDeg:noseSteeringRad*degrees,
      qHat:speedMs?state.angularVelocityBodyRadS[1]*trainer.data.model.chordM/(2*speedMs):null,
      pitchRateDegS:state.angularVelocityBodyRadS[1]*degrees,
      rHat:speedMs?state.angularVelocityBodyRadS[2]*trainer.data.model.spanM/(2*speedMs):null,
      flightPathDeg:Math.atan2(-downMs,Math.hypot(forwardMs,sideMs))*degrees,climbRateMs:-downMs,
      controls:controls??null,commandPhase:command?.commandPhase??null,betaFeedbackRadS2:command?.betaFeedbackRadS2??null,
      motorPowerW:controls?propulsionLoads(propulsion,state,environment,controls.throttle).electricalPowerW:null,
      wheels:wheelContactLoads(bench.gearProfile.gear,state,0,noseSteeringRad).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}))};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-350w-centerline-verification.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=readRepo(referencePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256)){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale continuation evidence: '+file);
  }
  assert.equal(reference.rotationTriggerMs,11);
  assert.equal(reference.problem4Closed,false);
  assert.deepEqual(feedback,reference.feedback);
  const {files}=trainerResearchInputs(directory);
  const required=reference.runs.filter(row=>row.pitchRateTaper);
  assert.equal(required.length,8);
  const runs=await withTrainerRuntime('trainer-350w-centerline-',patches,async runtime=>{
    stageCenterline(runtime);
    stageCenterlineSteering(runtime);
    const runGroup=centerlineGuidance=>Promise.all(required.map(reference=>new Promise((resolve,reject)=>{
      const {mode,step,schedule,rotation,rotationEstablished,separation,takeoffStop,reason}=reference;
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,centerlineGuidance,
        reference:{mode,step,schedule,rotation,rotationEstablished,separation,takeoffStop,reason}}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>code!==0&&reject(new Error('Centerline worker exited '+code)));
    })));
    return [...await runGroup({...guidance,noseWheel:true}),...await runGroup(guidance),...await runGroup(null)];
  });
  const matching=(a,b)=>a.mode===b.mode&&a.schedule.startMs===b.schedule.startMs;
  const comparison=runs.filter(r=>r.pilot!=='baseline').map(r=>{
    const base=runs.find(b=>b.pilot==='baseline'&&b.step===r.step&&matching(r,b));
    assert.ok(base);
    return {mode:r.mode,step:r.step,schedule:r.schedule,pilot:r.pilot,
      groundDriftReductionM:base.peakRollCrossTrackM-r.peakRollCrossTrackM,
      handoffDriftReductionM:Math.abs(base.takeoffStop.crossTrackM)-Math.abs(r.takeoffStop.crossTrackM),
      avoidedSiteFailure:!!base.siteFailure&&!r.siteFailure,completedInitialClimb:r.initialClimb};
  });
  const failureType=run=>run.reason?.match(/^(alphaDeg|betaDeg|pHat|qHat|rHat) /)?.[1]??run.reason;
  const refinement=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.pilot===a.pilot&&matching(r,a));
    assert.ok(b);
    return {mode:a.mode,schedule:a.schedule,pilot:a.pilot,
      outcomeAgrees:!!a.rotationEstablished===!!b.rotationEstablished&&a.sustainedLiftoff===b.sustainedLiftoff&&
        a.initialClimb===b.initialClimb&&failureType(a)===failureType(b)&&a.siteFailure?.boundary===b.siteFailure?.boundary,
      takeoffStopDistanceDeltaM:Math.abs(a.takeoffStop.distanceM-b.takeoffStop.distanceM),
      terminalDistanceDeltaM:Math.abs(a.terminal.distanceM-b.terminal.distanceM),
      terminalCrossTrackDeltaM:Math.abs(a.terminal.crossTrackM-b.terminal.crossTrackM)};
  });
  const sources=[...Object.keys(reference.sourceSha256),referencePath,'scripts/verify-trainer-350w-centerline.mjs',
    'simulation/trainer-350w-liftoff.runtime.patch','scripts/stage-trainer-centerline-steering.mjs'];
  const evidence={schemaVersion:1,powerLimitW:350,rotationTriggerMs:11,trainerValidated:false,problem4Closed:false,
    scope:'Calm air, comparing rudder-only and nose-wheel centerline guidance during ground roll with the pitch-rate taper enabled.',
    feedback,guidance,steeringProfile,runs,comparison,refinement,
    sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await runReplay(workerData));
