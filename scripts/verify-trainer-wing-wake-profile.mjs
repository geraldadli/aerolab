import assert from 'node:assert/strict';
import {copyFileSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageBenchPower} from './stage-trainer-bench-power.mjs';
import {createWingWakeProfile,wingWakeMeasurements,measuredWingShape,reservedRadii} from '../simulation/trainer-wing-wake-profile.mjs';
import {LOW_ADVANCE_WAKE} from '../simulation/runtime/trainer-propwash-profile.js';

const baselinePath='docs/trainer-350w-forward-wheel-separation.json';
const modelPath='simulation/trainer-wing-wake-profile.mjs';
const sourceUrl='https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=4';
const sourcePdfSha256='bd4ddeab53a72c828cf809ce8f4ddb645ec92c113117beb6696236dbb861e801';
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

function stage(runtime){
  stageBenchPower(runtime);
  for(const file of ['trainer-forward-propeller', 'trainer-wing-wake-profile']){
    copyFileSync(path.join(repo,'simulation',file+'.mjs'),path.join(runtime,file+'.js'));
  }
  edit('trainer-propulsion.js',[
    ["import {airRelativeVelocityBody}","import {forwardPropellerPoint} from './trainer-forward-propeller.js';\nimport {airRelativeVelocityBody}"],
    ['  const battery=model.pack?', `  const nominalShaftPowerW=electricalPowerW*model.motorEfficiency;
  const forward=forwardPropellerPoint(model.benchPower.forward,axial,nominalShaftPowerW,rho,model.diameterM);
  if(forward){
    rpm+=forward.weight*(forward.rpm-rpm);
    thrust+=forward.weight*(forward.thrustN-thrust);
    shaftPowerW+=forward.weight*(nominalShaftPowerW-shaftPowerW);
    diskPowerW=thrust*(axial+induced(thrust));
    if(diskPowerW>shaftPowerW)throw new RangeError('Forward propeller momentum power exceeds shaft power.');
  }
  const battery=model.pack?`],
  ]);
  edit('trainer-installation.js',[
    ["import {wakeProfileAt}","import {createWingWakeProfile} from './trainer-wing-wake-profile.js';\nimport {LOW_ADVANCE_WAKE,wakeProfileAt}"],
    ['const rad = Math.PI/180;', 'const rad = Math.PI/180;\nconst wingWakeAt=createWingWakeProfile(LOW_ADVANCE_WAKE.observed);'],
    ["'tailSwirl','finSwirlTransport'].includes(key)", "'tailSwirl','finSwirlTransport','measuredWingProfile'].includes(key)"],
    ['const sampleAxial = (pointM,wingShiftM=0)=>{','const sampleAxial = (pointM,wingShiftM=0,atWing=false)=>{'],
    [`      const profile = wakeProfileAt({distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake});`,`      const args={distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake};
      const prior=wakeProfileAt(args);
      const profile=atWing?wingWakeAt({...args,prior}):prior;`],
    ['state,table:model.table,propulsion,prop,sampleAxial}) : null;',
      `state,table:model.table,propulsion,prop,sampleAxial}) : null;
    const wingRedirect=model.measuredWingProfile&&redirect?createWakeRedirectionSampler({mode:model.wakeRedirection,
      state,table:model.table,propulsion,prop,sampleAxial:(point,shift)=>sampleAxial(point,shift,true)}):null;`],
    ['const sample = redirect(pointM);','const sample = (name===\'wing\'&&wingRedirect?wingRedirect:redirect)(pointM);'],
    ['const sample = sampleAxial(pointM);', "const sample = sampleAxial(pointM,0,name==='wing'&&model.measuredWingProfile);"],
    ['        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);',
      `        if(environment.auditWingWake&&name==='wing'){
          const detail=diagnostics.wingWakeAudit??={forceBodyN:[0,0,0],axialAreaMsM2:0,peakMs:0};
          detail.forceBodyN=add(detail.forceBodyN,after.map((value,i)=>value-before[i]));
          detail.axialAreaMsM2+=velocity[0]*areaM2;
          detail.peakMs=Math.max(detail.peakMs,velocity[0]);
        }
        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);`],
  ]);
  edit('calm-takeoff.js',[
    ["!['acceleration','rotation','liftoff'].includes(stopAfter)", "!['acceleration','rotation','liftoff','first-separation'].includes(stopAfter)"],
    ['      record(command,ramp);',"      record(command,ramp);\n      if(stopAfter==='first-separation'&&liftoff){completed=true;break;}"],
  ]);
  function edit(name,edits){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of edits){
      assert.equal(source.split(before).length,2,'Missing or ambiguous wing wake insertion point: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

async function replay({runtime,files,benchPower,centerlineGuidance,reference}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{calibratedAirLoads},
    {propulsionLoads},{wheelContactLoads},{bodyToWorld,eulerFromQuaternion},{actuatorRamp},{interpolateSiteState}]
    =await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion',
      'wheel-contact','rigid-body','flight-actuators','flight-site'].map(fly));
  const {mode,step,airStepS,schedule}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const options={powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance,benchPower,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')}};
  const wash={tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
    swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode};
  const original=createCalmTakeoff(bench,{...options,installationOptions:wash});
  const active=createCalmTakeoff(bench,{...options,installationOptions:{...wash,measuredWingProfile:true}});
  assert.equal(active.controller.rotationSpeedMs,11);
  assert.equal(active.propulsion.deliveredPowerLimitW,325);
  const run=runCalmTakeoff(active,{maxSubstepS:step,maxTimeS:4.5,stopAfter:'first-separation'});
  const history=[...run.trace];
  if(history.at(-1).timeS<run.state.timeS)history.push({state:run.state,actuators:run.actuators,
    timeS:run.state.timeS,airspeedMs:Math.hypot(...run.state.velocityWorldMs)});
  const terminal=sample(run.state,run.actuators);
  const matched=[9.5,10,10.5,10.75,10.9].map(speed=>{
    const i=history.findIndex(row=>row.airspeedMs>=speed);
    if(i<=0)return {speed,sample:null};
    const a=history[i-1],b=history[i];
    let low=0,high=1;
    for(let k=0;k<34;k++){
      const f=(low+high)/2;
      const v=a.state.velocityWorldMs.map((x,j)=>x+f*(b.state.velocityWorldMs[j]-x));
      if(Math.hypot(...v)>=speed)high=f;
      else low=f;
    }
    const state=interpolateSiteState(a.state,b.state,high);
    const controls=b.command?actuatorRamp(a.actuators,b.command.requested,state.timeS-a.timeS).achieved:
      Object.fromEntries(Object.entries(a.actuators).map(([key,value])=>[key,value+high*(b.actuators[key]-value)]));
    return {speed,sample:sample(state,controls)};
  });
  const separation=run.events.filter(e=>e.type==='separation').slice(-3).map(e=>({
    wheel:e.wheel,phase:e.phase,timeBracketS:e.timeBracketS,airspeedMs:Math.hypot(...e.state.velocityWorldMs)}));
  const result={mode,step,airStepS,schedule,reason:run.reason,rotation:run.rotation,rotationEstablished:run.rotationEstablished,
    liftoff:run.liftoff,terminal,matched,separation,reference:{reason:reference.refined.reason,
      rotationEstablished:reference.refined.rotationEstablished,terminal:reference.refined.terminal,
      matched10p9:reference.refined.matched[10.9],lastSeparation:reference.refined.lastSeparation?.after.speedMs??null}};
  console.log(JSON.stringify({mode,step,schedule,reason:run.reason,rotation:!!run.rotation,
    rotationEstablished:!!run.rotationEstablished,terminalSpeed:terminal.airspeedMs,
    matched10p9:matched.at(-1),separation}));
  return result;

  function sample(state,controls){
    const up=force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    const loads=model=>calibratedAirLoads(bench.air,state,{...model.environment,auditWingWake:true},controls);
    const a=loads(original),b=loads(active);
    const aWing=a.installation.wingWakeAudit??{forceBodyN:[0,0,0],axialAreaMsM2:0,peakMs:0};
    const bWing=b.installation.wingWakeAudit??{forceBodyN:[0,0,0],axialAreaMsM2:0,peakMs:0};
    assert.ok(Math.abs(up(b.forceBodyN)-up(a.forceBodyN)-up(bWing.forceBodyN)+up(aWing.forceBodyN))<1e-9);
    const p=propulsionLoads(active.propulsion,state,active.environment,controls.throttle);
    const identical=propulsionLoads(original.propulsion,state,original.environment,controls.throttle);
    assert.deepEqual(p,identical);
    const g=wheelContactLoads(bench.gearProfile.gear,state);
    return {timeS:state.timeS,airspeedMs:Math.hypot(...state.velocityWorldMs),distanceM:state.positionWorldM[0],
      advanceRatio:p.rpm>0?p.axialAirspeedMs/(p.rpm/60*active.propulsion.diameterM):null,
      thrustN:p.thrustN,pitchDeg:eulerFromQuaternion(state.orientationBodyToWorld)[1]*180/Math.PI,
      wheels:g.contacts.map(({id,normalN,gapM})=>({id,normalN,gapM})),
      wingUpN:up(bWing.forceBodyN),atSamePoseOriginalWingUpN:up(aWing.forceBodyN),
      wingPeakMs:bWing.peakMs,atSamePoseOriginalWingPeakMs:aWing.peakMs,
      wingAxialAreaMsM2:bWing.axialAreaMsM2,atSamePoseOriginalWingAxialAreaMsM2:aWing.axialAreaMsM2,
      netUpWithoutWheelsN:up(b.forceBodyN)+up(p.forceBodyN)-bench.body.massKg*bench.gravityMs2};
  }
}

async function main(){
  const [directory,output=path.join(repo,'docs/trainer-350w-wing-wake-profile.json')]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const baseline=readRepo(baselinePath),prior=readRepo('docs/trainer-350w-bench-power-replays.json'),
    forward=readRepo('docs/trainer-350w-forward-propeller-replays.json');
  const installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  assert.equal(baseline.rotationTriggerMs,11);
  assert.equal(baseline.clearanceDistanceToleranceM,.05);
  assert.equal(baseline.problem4Closed,false);
  for(const [file,digest] of Object.entries(baseline.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  const sources=new Set([...Object.keys(baseline.sourceSha256),baselinePath,modelPath,
    'simulation/runtime/trainer-propwash-profile.js','scripts/verify-trainer-wing-wake-profile.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const holdout=wingWakeMeasurements.map(({advanceRatio,observed})=>{
    const count=observed.length-reservedRadii.length;
    const fit=measuredWingShape(observed),flat=observed.filter(([r])=>!reservedRadii.includes(r))
      .reduce((sum,[,u])=>sum+u-1,0)/count;
    const points=observed.filter(([r])=>reservedRadii.includes(r)).map(([r,u])=>({r,measured:u,estimate:1+fit(r),flat:1+flat}));
    const rms=key=>Math.sqrt(points.reduce((sum,p)=>sum+(p[key]-p.measured)**2,0)/points.length);
    assert.ok(rms('estimate')<rms('flat'));
    return {advanceRatio,shapeRms:rms('estimate'),flatRms:rms('flat'),points};
  });
  const momentumCheck=checkRadialMomentum();
  const {files}=trainerResearchInputs(directory);
  const benchPower={table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
    blend:prior.benchPower.blend,forward:forward.data.maps};
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const runs=await withTrainerRuntime('trainer-wing-wake-profile-',patches,async runtime=>{
    stage(runtime);
    return Promise.all(baseline.runs.map(reference=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,benchPower,centerlineGuidance,reference}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Wing wake replay worker exited '+code));});
    })));
  });
  assert.equal(runs.length,8);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.mode===a.mode&&r.step===.00025&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    return {mode:a.mode,schedule:a.schedule,agreement:a.reason===b.reason&&!!a.rotation===!!b.rotation&&
      !!a.rotationEstablished===!!b.rotationEstablished,terminalSpeedDeltaMs:Math.abs(a.terminal.airspeedMs-b.terminal.airspeedMs)};
  });
  writeFileSync(output,JSON.stringify({schemaVersion:1,rotationTriggerMs:11,clearanceDistanceToleranceM:.05,
    trainerValidated:false,problem4Closed:false,clearanceRetested:false,sourceUrl,sourcePdfSha256,
    digitization:'Figure 5(b–c) azimuthal averages from the color scale. Up to eight samples at 30, 60, 120, 150, 210, 240, 300 and 330 degrees, excluding unplotted locations. The outer taper to zero at 1.2 radii is assumed.',
    scope:'Offline first-separation test. Only main-wing axial wake sampling uses the new azimuthally averaged profile. Thrust uses the existing advancing propeller curve.',
    observations:[LOW_ADVANCE_WAKE,...wingWakeMeasurements],holdout,momentumCheck,runs,comparisons,sourceSha256},null,2)+'\n');
}

function checkRadialMomentum(){
  const sample=createWingWakeProfile(LOW_ADVANCE_WAKE.observed);
  const diameter=.3048,propellerRadiusM=diameter/2,rpm=6000;
  const wake={speedIncreaseMs:4,radiusM:.92*propellerRadiusM};
  const prior=r=>{
    const t=Math.max(0,Math.min(1,(r/wake.radiusM-.75)/.5));
    return wake.speedIncreaseMs*(1-t*t*(3-2*t));
  };
  const at=(j,x)=>sample({distanceM:x*diameter,propellerRadiusM,axialMs:j*rpm/60*diameter,rpm,wake,prior});
  for(const [j,x] of [[.10,1.4],[.65,1.4],[.35,0]])assert.equal(at(j,x),prior);
  return [.28,.35,.40,.50,.56].map(advanceRatio=>{
    const speed=advanceRatio*rpm/60*diameter,profile=at(advanceRatio,1.4);
    const integrate=fn=>{
      const dr=1.3*propellerRadiusM/800;
      let sum=0;
      for(let i=0;i<800;i++){
        const radius=(i+.5)*dr,u=fn(radius);
        sum+=radius*dr*u*(speed+u);
      }
      return sum;
    };
    const fractionalError=Math.abs(integrate(profile)/integrate(prior)-1);
    assert.ok(fractionalError<1e-4);
    return {advanceRatio,fractionalError};
  });
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
