import assert from 'node:assert/strict';
import {copyFileSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageBenchPower} from './stage-trainer-bench-power.mjs';
import {scaleWakeExcess,wingWakeBoundAt,wingWakeTransition} from '../simulation/trainer-wing-wake-bounds.mjs';

const boundsPath='docs/trainer-inner-wing-wake-bounds.json';
const wingPath='docs/trainer-350w-wing-wake-profile.json';
const previousFlightPath='docs/trainer-350w-forward-propeller-replays.json';
const outputPath='docs/trainer-350w-wing-wake-bound-replays.json';
const modelPath='simulation/trainer-wing-wake-bounds.mjs';
const toleranceM=.05;
const rotationTriggerMs=11;
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

function stage(runtime){
  stageBenchPower(runtime);
  for(const file of ['trainer-forward-propeller','trainer-wing-wake-profile','trainer-wing-wake-bounds']){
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
    ["import {wakeProfileAt}",`import {createWingWakeProfile} from './trainer-wing-wake-profile.js';
import {scaleWakeExcess,wingWakeBoundAt} from './trainer-wing-wake-bounds.js';
import {LOW_ADVANCE_WAKE,wakeProfileAt}`],
    ['const rad = Math.PI/180;',`const rad = Math.PI/180;
const wingWakeAt=createWingWakeProfile(LOW_ADVANCE_WAKE.observed);
const rotationStart=new WeakMap();
export function markWingWakeRotation(installation,timeS){
  if(installation?.wingWakeBound)rotationStart.set(installation,timeS);
}`],
    ["'tailSwirl','finSwirlTransport'].includes(key)", "'tailSwirl','finSwirlTransport','wingWakeBound'].includes(key)"],
    ['    const sampleAxial = (pointM,wingShiftM=0)=>{',`    const rotationTime=rotationStart.get(model);
    const budget=model.wingWakeBound?wingWakeBoundAt(model.wingWakeBound,prop.axialAirspeedMs,
      rotationTime===undefined?null:state.timeS-rotationTime):null;
    const diskArea=Math.PI*(propulsion.diameterM/2)**2;
    const wingInduced=budget?.thrustRatio===1||!budget?prop.inducedVelocityMs:
      Math.sqrt(prop.axialAirspeedMs**2/4+prop.thrustN*budget.thrustRatio/(2*rho*diskArea))-prop.axialAirspeedMs/2;
    const sampleAxial = (pointM,wingShiftM=0,atWing=false)=>{`],
    ['const wake = axialWakeAt(x,propulsion.diameterM/2,prop.axialAirspeedMs,prop.inducedVelocityMs);',
      'const wake = axialWakeAt(x,propulsion.diameterM/2,prop.axialAirspeedMs,atWing?wingInduced:prop.inducedVelocityMs);'],
    [`      const profile = wakeProfileAt({distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake});
      return {increaseMs:profile(radialDistance),nominalIncreaseMs};`,`      const args={distanceM:x,propellerRadiusM:propulsion.diameterM/2,
        axialMs:prop.axialAirspeedMs,rpm:prop.rpm,wake};
      const prior=wakeProfileAt(args);
      const profile=atWing?wingWakeAt({...args,prior}):prior;
      const excess=profile(radialDistance);
      return {increaseMs:atWing?scaleWakeExcess(prop.axialAirspeedMs,excess,budget.momentumFraction):excess,nominalIncreaseMs};`],
    ['state,table:model.table,propulsion,prop,sampleAxial}) : null;',`state,table:model.table,propulsion,prop,sampleAxial}) : null;
    const wingRedirect=budget&&redirect?createWakeRedirectionSampler({mode:model.wakeRedirection,
      state,table:model.table,propulsion,prop,sampleAxial:(point,shift)=>sampleAxial(point,shift,true)}):null;`],
    ['const sample = redirect(pointM);', "const sample = (name==='wing'&&wingRedirect?wingRedirect:redirect)(pointM);"],
    ['const sample = sampleAxial(pointM);', "const sample = sampleAxial(pointM,0,name==='wing'&&!!budget);"],
    ['        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);',`        if(environment.auditWingWake&&name==='wing'){
          const detail=diagnostics.wingWakeAudit??={forceBodyN:[0,0,0],innerAxialAreaMsM2:0};
          detail.forceBodyN=add(detail.forceBodyN,after.map((value,i)=>value-before[i]));
          if(Math.abs(pointM[1]-propulsion.offsetBodyM[1])<=propulsion.diameterM/2)detail.innerAxialAreaMsM2+=velocity[0]*areaM2;
        }
        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);`],
  ]);
  edit('calm-takeoff.js',[
    ['import {createTrainerInstallation}', 'import {createTrainerInstallation,markWingWakeRotation}'],
    ['  record();','  markWingWakeRotation(environment.installation,undefined);\n  record();'],
    ['        handoff={timeS:s.timeS,','        markWingWakeRotation(environment.installation,s.timeS);\n        handoff={timeS:s.timeS,'],
  ]);
  function edit(name,edits){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of edits){
      assert.equal(source.split(before).length,2,'Missing or ambiguous wing-bound insertion point: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,source);
  }
}

function deriveProfiles(bounds){
  return [6,6.5].map(startMs=>{
    const snapshots=bounds.cases.filter(c=>c.schedule.startMs===startMs);
    return Object.fromEntries(['lower','upper'].map((name,i)=>{
      const momentumFraction=i?Math.max(...bounds.momentumFractions):Math.min(...bounds.momentumFractions);
      const select=i?Math.max:Math.min;
      const thrustRatioKnots=[10.75,10.9].map(speedMs=>({speedMs,ratio:select(...snapshots.filter(c=>c.speed===speedMs)
        .map(c=>c.thrustCurve.thrusts[i]/c.replayReference.thrustN))}));
      const bound={momentumFraction,thrustRatioKnots};
      for(const {speedMs,ratio} of thrustRatioKnots){
        assert.deepEqual(wingWakeBoundAt(bound,speedMs,null),{thrustRatio:ratio,momentumFraction,weight:1});
      }
      for(const result of [wingWakeBoundAt(bound,9.5,null),wingWakeBoundAt(bound,11,.2)]){
        assert.deepEqual(result,{thrustRatio:1,momentumFraction:1,weight:0});
      }
      return [name,bound];
    }));
  });
}

async function replay({runtime,files,benchPower,centerlineGuidance,reference,bound,name,control}){
  const load=module=>import(pathToFileURL(path.join(runtime,module+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},{calibratedAirLoads},
    {bodyToWorld,eulerFromQuaternion},{wheelContactLoads},{propulsionLoads},{actuatorRamp},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState}]
    =await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','calibrated-air','rigid-body',
      'wheel-contact','trainer-propulsion','flight-actuators','flight-site'].map(load));
  const {mode,step,airStepS,schedule}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const table=readRepo('simulation/data/trainer-installation-v1.json');
  const model=createCalmClimb(bench,{powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,
    centerlineGuidance,benchPower,stabilizeClimbLimit:true,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...table,swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound},
  });
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.mission.planeHeightM,15);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS:14});
  const {baseline,trace,envelope,clearanceEvent}=run;
  if(control){
    assert.equal(run.reason,reference.reason);
    assert.equal(run.state.timeS,reference.terminal.timeS);
    assert.ok(Math.abs(Math.hypot(...run.state.velocityWorldMs)-reference.terminal.airspeedMs)<1e-9);
  }
  const environment={...model.takeoff.environment,auditWingWake:true};
  const innerArea=table.surfaces.wing.stations.filter(({pointM})=>Math.abs(pointM[1])<=.1524)
    .reduce((sum,s)=>sum+s.areaM2,0);
  const firstClearTick=baseline.liftoff?.timeBracketS[1]??baseline.state.timeS;
  const lastEvents=baseline.events.filter(e=>e.type==='separation'&&e.timeBracketS[1]<=firstClearTick+1e-9).slice(-3);
  const allWheelSeparation=(baseline.liftoff||baseline.reason==='Uncommanded liftoff before rotation.')&&lastEvents.length?
    lastEvents.map(event=>({id:event.wheel,phase:event.phase,bracketS:event.timeBracketS,airspeedMs:Math.hypot(...event.state.velocityWorldMs),
      distanceM:event.state.positionWorldM[0],pitchDeg:eulerFromQuaternion(event.state.orientationBodyToWorld)[1]*180/Math.PI})):null;
  if(allWheelSeparation){
    const event=lastEvents.at(-1);
    assert.ok(wheelContactLoads(bench.gearProfile.gear,event.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  }
  const atRotation=baseline.rotation?trace.find(row=>row.timeS===baseline.rotation.timeS):null;
  if(baseline.rotation)assert.ok(atRotation&&baseline.rotation.airspeedMs>=rotationTriggerMs);
  const history=trace.filter(row=>row.timeS<=firstClearTick+1e-9);
  if(!baseline.liftoff&&history.at(-1).timeS<baseline.state.timeS){
    history.push({state:baseline.state,actuators:baseline.actuators,timeS:baseline.state.timeS,
      airspeedMs:Math.hypot(...baseline.state.velocityWorldMs)});
  }
  const matched=Object.fromEntries([10.75,10.9].map(speed=>[speed,atSpeed(speed)]));
  const site=createFlightSite(),assessment=assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const geometry=prepareCollisionGeometry(envelope);
  const passage=assessment.passages[0],far=site.obstacles[0].maxWorldM[0]+site.contactMarginM;
  const finish={recordedM:clearanceEvent?.positionWorldM[0]??null,
    interpolatedM:crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(envelope,state,15).cleared),
    obstacleExitM:crossing(passage.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>far),
    siteOk:assessment.ok,siteStatus:assessment.status,siteFailure:assessment.failure};
  const result={name,mode,step,airStepS,schedule,reason:run.reason,terminalTimeS:run.state.timeS,
    rotation:baseline.rotation,rotationEstablished:baseline.rotationEstablished,matched,atRotation:atRotation?sample(atRotation.state,atRotation.actuators):null,
    allWheelSeparation,firstLiftoffTick:baseline.liftoff,sustainedClimb:run.sustained,solverOk:run.ok,finish};
  console.log(JSON.stringify({name,mode,step,powerW:schedule.powerFraction*350,reason:run.reason,rotation:!!baseline.rotation,
    rotationEstablished:!!baseline.rotationEstablished,climb:!!run.sustained,lastWheel:allWheelSeparation?.at(-1),
    wheelLoads10p9:matched[10.9]?.wheels.map(w=>w.normalN),finish}));
  return result;

  function sample(state,actuators){
    const air=calibratedAirLoads(bench.air,state,environment,actuators);
    const prop=propulsionLoads(model.takeoff.propulsion,state,environment,actuators.throttle);
    const wheels=wheelContactLoads(bench.gearProfile.gear,state).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM}));
    const detail=air.installation.wingWakeAudit;
    const up=force=>-bodyToWorld(state.orientationBodyToWorld,force)[2];
    return {timeS:state.timeS,speedMs:Math.hypot(...state.velocityWorldMs),distanceM:state.positionWorldM[0],
      pitchDeg:eulerFromQuaternion(state.orientationBodyToWorld)[1]*180/Math.PI,wheels,
      totalWheelNormalN:wheels.reduce((sum,w)=>sum+w.normalN,0),
      wingMeanPropwashMs:(detail?.innerAxialAreaMsM2??0)/innerArea,wingPropwashUpN:detail?up(detail.forceBodyN):0,
      netUpWithoutWheelsN:up(air.forceBodyN)+up(prop.forceBodyN)-bench.body.massKg*bench.gravityMs2,actualThrustN:prop.thrustN};
  }

  function atSpeed(target){
    const i=history.findIndex(row=>row.airspeedMs>=target);
    if(i<=0)return null;
    const a=history[i-1],b=history[i];
    const state=interpolateCrossing(a.state,b.state,s=>Math.hypot(...s.velocityWorldMs)>=target);
    const f=(state.timeS-a.timeS)/(b.timeS-a.timeS);
    const actuators=b.command?actuatorRamp(a.actuators,b.command.requested,state.timeS-a.timeS).achieved:
      Object.fromEntries(Object.entries(a.actuators).map(([key,value])=>[key,value+f*(b.actuators[key]-value)]));
    return sample(state,actuators);
  }

  function crossing(bracket,predicate){
    if(!bracket)return null;
    const i=trace.findIndex(row=>row.timeS===bracket[1]);
    assert.ok(i>0);
    return interpolateCrossing(trace[i-1].state,trace[i].state,predicate).positionWorldM[0];
  }

  function interpolateCrossing(a,b,predicate){
    assert.ok(!predicate(a)&&predicate(b));
    let low=0,high=1;
    for(let i=0;i<40;i++){
      const f=(low+high)/2;
      if(predicate(interpolateSiteState(a,b,f)))high=f;
      else low=f;
    }
    return interpolateSiteState(a,b,high);
  }
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the trainer span-search directory.');
  const bounds=readRepo(boundsPath),prior=readRepo(wingPath),forward=readRepo(previousFlightPath);
  const benchReference=readRepo('docs/trainer-350w-bench-power-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  for(const r of [bounds,prior,forward]){
    assert.equal(r.rotationTriggerMs,rotationTriggerMs);
    assert.equal(r.clearanceDistanceToleranceM,toleranceM);
    assert.equal(r.problem4Closed,false);
    for(const [file,hash] of Object.entries(r.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  const sources=new Set([...Object.keys(bounds.sourceSha256),boundsPath,modelPath,'scripts/verify-trainer-inner-wing-wake-bounds.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const profiles=deriveProfiles(bounds);
  const momentumFraction=Math.min(...bounds.momentumFractions);
  const v=10.9,u=5,scaled=scaleWakeExcess(v,u,momentumFraction);
  assert.ok(Math.abs(scaled*(v+scaled)-momentumFraction*u*(v+u))<1e-12&&scaled<u);
  const {files}=trainerResearchInputs(directory);
  const benchPower={table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
    blend:benchReference.benchPower.blend,forward:forward.data.maps};
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const {control,runs}=await withTrainerRuntime('trainer-wing-wake-bound-replays-',patches,async runtime=>{
    stage(runtime);
    const launch=(reference,name,bound,control=false)=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,benchPower,centerlineGuidance,reference,name,bound,control}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Wing wake bounds replay worker exited '+code));});
    });
    const identity={momentumFraction:1,thrustRatioKnots:[{speedMs:10.75,ratio:1},{speedMs:10.9,ratio:1}]};
    const sweep=name=>Promise.all(prior.runs.map(reference=>launch(reference,name,profiles[reference.schedule.startMs===6?0:1][name])));
    const [control,upper]=await Promise.all([launch(prior.runs[0],'archived-profile',identity,true),sweep('upper')]);
    const lower=await sweep('lower');
    return {control,runs:[...upper,...lower]};
  });
  assert.equal(runs.length,16);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.step===.00025&&r.name===a.name&&r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs);
    assert.ok(b);
    const diff=(x,y)=>x==null||y==null?null:Math.abs(x-y);
    const distances=Object.fromEntries(['recordedM','interpolatedM','obstacleExitM'].map(key=>[key,diff(a.finish[key],b.finish[key])]));
    const check=Object.values(distances);
    const apply=a.finish.recordedM!==null||b.finish.recordedM!==null||a.finish.siteOk||b.finish.siteOk;
    return {name:a.name,mode:a.mode,schedule:a.schedule,sameOutcome:a.reason===b.reason&&
      !!a.rotationEstablished===!!b.rotationEstablished&&a.finish.siteStatus===b.finish.siteStatus,
      liftoffSpeedDeltaMs:diff(a.allWheelSeparation?.at(-1)?.airspeedMs,b.allWheelSeparation?.at(-1)?.airspeedMs),
      wheelLoadDeltasN:a.matched[10.9]&&b.matched[10.9]?a.matched[10.9].wheels.map((w,i)=>Math.abs(w.normalN-b.matched[10.9].wheels[i].normalN)):null,
      clearanceDeltasM:distances,clearanceWithinTolerance:apply?check.every(d=>d!==null&&d<=toleranceM):null};
  });
  assert.equal(comparisons.length,8);
  writeFileSync(output,JSON.stringify({schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,rotationTriggerMs,
    clearanceDistanceToleranceM:toleranceM,problem4Closed:false,trainerValidated:false,wingWakeTransition,profiles,control,runs,comparisons,sourceSha256,
    scope:'Offline late ground-roll sensitivity. Use the earlier thrust and axial-momentum endpoints at 10.75–10.9 m/s. Hold nearest thrust ratio outside those samples and blend into the bound before rotation and out after the command. Only main-wing wake sampling is varied.'},null,2)+'\n');
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
