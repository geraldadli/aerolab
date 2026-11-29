import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';
import {wingWakeBoundAt} from '../simulation/trainer-wing-wake-bounds.mjs';

const endpointsPath='docs/trainer-350w-wing-wake-bound-replays.json';
const reportPath='docs/trainer-350w-wing-wake-onset.json';
const initialLevels=[.25,.5,.75];
const rotationTriggerMs=11;
const toleranceM=.05;
const readRepo=file=>read(path.join(repo,file));
const lerp=(a,b,f)=>a+(b-a)*f;
const key=r=>r.mode+'/'+r.schedule.startMs;
const early=phase=>phase==='before-command'||phase==='before-established-rotation';

function stage(runtime){
  stageWingWakeBounds(runtime);
  const file=path.join(runtime,'calm-takeoff.js');
  let source=readFileSync(file,'utf8');
  for(const [before,after] of [
    ["'stopAfter','takeoffCrosswindMs'].includes(key)","'stopAfter','takeoffCrosswindMs','resume'].includes(key)"],
    ['stopAfter=\'liftoff\',takeoffCrosswindMs=0}=options;', "stopAfter='liftoff',takeoffCrosswindMs=0,resume=null}=options;"],
    ["!['acceleration','rotation','liftoff'].includes(stopAfter)","!['acceleration','rotation','liftoff','first-separation','pre-wake'].includes(stopAfter)"],
    ['  let noseSteeringRad=0;',`  let noseSteeringRad=0;
  if(resume){
    ({state:s,actuators,energyWh,noseSteeringRad}=resume);
  }`],
    ['for(let tick=0;tick<Math.floor(maxTimeS/model.controller.periodS);tick++){',
      'for(let tick=resume?Math.round(s.timeS/model.controller.periodS):0;tick<Math.floor(maxTimeS/model.controller.periodS);tick++){'],
    ['      record(command,ramp);',`      record(command,ramp);
      if(stopAfter==='first-separation'&&liftoff){completed=true;break;}
      if(stopAfter==='pre-wake'&&now.speed>=9.2){completed=true;break;}`],
  ]){
    assert.equal(source.split(before).length,2,'Changed first-separation insertion point');
    source=source.replace(before,after);
  }
  writeFileSync(file,source);
}

function interpolateBound({lower,upper},level){
  assert.ok(level>=0&&level<=1);
  if(level===0)return lower;
  if(level===1)return upper;
  return {momentumFraction:lerp(lower.momentumFraction,upper.momentumFraction,level),
    thrustRatioKnots:lower.thrustRatioKnots.map(({speedMs,ratio},i)=>{
      assert.equal(speedMs,upper.thrustRatioKnots[i].speedMs);
      return {speedMs,ratio:lerp(ratio,upper.thrustRatioKnots[i].ratio,level)};
    })};
}

function observedPhase(run){
  if(!run.allWheelSeparation)return 'no-confirmed-separation';
  if(run.reason==='Uncommanded liftoff before rotation.')return 'before-command';
  if(!run.rotation||!run.firstLiftoffTick)return 'no-confirmed-separation';
  return run.rotationEstablished?'after-established-rotation':'before-established-rotation';
}

async function replay({runtime,files,config,reference,bound,level,verify,checkpoint}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{calibratedAirLoads},
    {wheelContactLoads},{eulerFromQuaternion},{interpolateSiteState},{actuatorRamp}]
    =await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','wheel-contact','rigid-body',
      'flight-site','flight-actuators'].map(load));
  const {mode,step,airStepS,schedule}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const table=readRepo('simulation/data/trainer-installation-v1.json');
  const model=createCalmTakeoff(bench,{...config,powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...table,swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',
      swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound},
  });
  assert.equal(model.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.controller.periodS,.01);
  assert.equal(model.propulsion.deliveredPowerLimitW,325);
  if(!checkpoint){
    const prefix=runCalmTakeoff(model,{maxSubstepS:step,maxTimeS:4.5,stopAfter:'pre-wake'});
    assert.ok(prefix.ok&&!prefix.rotation&&!prefix.liftoff);
    const {state,actuators,energyWh,noseSteeringRad,propulsion,contacts,airspeedMs}=prefix.trace.at(-1);
    assert.ok(airspeedMs<9.4&&propulsion.axialAirspeedMs<9.4&&contacts.every(w=>w.normalN>0));
    checkpoint={state,actuators,energyWh,noseSteeringRad};
  }
  const run=runCalmTakeoff(model,{maxSubstepS:step,maxTimeS:4.5,stopAfter:'first-separation',resume:checkpoint});
  const wheelEvents=run.events.filter(e=>e.type==='separation');
  const last=wheelEvents.at(-1);
  const gotClear=!!(run.liftoff||run.reason==='Uncommanded liftoff before rotation.');
  if(gotClear){
    assert.ok(last&&wheelContactLoads(bench.gearProfile.gear,last.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
  }
  const allWheelSeparation=gotClear?{phase:last.phase,id:last.wheel,bracketS:last.timeBracketS,
    airspeedMs:Math.hypot(...last.state.velocityWorldMs),distanceM:last.state.positionWorldM[0],
    pitchDeg:eulerFromQuaternion(last.state.orientationBodyToWorld)[1]*180/Math.PI}:null;
  const rotation=run.rotation,rotationEstablished=run.rotationEstablished;
  if(rotation)assert.ok(rotation.airspeedMs>=rotationTriggerMs);
  if(verify){
    assert.equal(run.reason,reference.reason);
    assert.deepEqual(rotation,reference.rotation);
    assert.deepEqual(run.liftoff,reference.firstLiftoffTick);
    assert.deepEqual(allWheelSeparation,reference.allWheelSeparation.at(-1));
  }
  const atRotation=rotation?run.trace.find(row=>row.timeS===rotation.timeS):null;
  const history=[...run.trace];
  if(history.at(-1).timeS<run.state.timeS)history.push({
    timeS:run.state.timeS,state:run.state,actuators:run.actuators,airspeedMs:Math.hypot(...run.state.velocityWorldMs),
  });
  const area=table.surfaces.wing.stations.filter(s=>Math.abs(s.pointM[1])<=model.propulsion.diameterM/2)
    .reduce((sum,s)=>sum+s.areaM2,0);
  const result={mode,step,airStepS,schedule,level,bound,reason:run.reason,rotation,rotationEstablished,
    firstLiftoffTick:run.liftoff,allWheelSeparation,atRotation:atRotation?sample(atRotation.state,atRotation.actuators):null,
    at10p75:atSpeed(10.75),at10p9:atSpeed(10.9)};
  result.outcome=observedPhase(result);
  console.log(JSON.stringify({mode,powerW:350*schedule.powerFraction,step,level,outcome:result.outcome,reason:run.reason,
    separationMs:allWheelSeparation?.airspeedMs,wingMs:result.at10p75?.meanInnerWakeMs,
    wheels10p75:result.at10p75?.totalWheelNormalN}));
  return {result,checkpoint};

  function atSpeed(speed){
    const i=history.findIndex(row=>row.airspeedMs>=speed);
    if(i<=0)return null;
    const a=history[i-1],b=history[i];
    let low=0,high=1;
    for(let j=0;j<36;j++){
      const f=(low+high)/2;
      const v=a.state.velocityWorldMs.map((v,k)=>lerp(v,b.state.velocityWorldMs[k],f));
      if(Math.hypot(...v)<speed)low=f;
      else high=f;
    }
    const state=interpolateSiteState(a.state,b.state,high);
    const controls=b.command?actuatorRamp(a.actuators,b.command.requested,state.timeS-a.state.timeS).achieved:
      Object.fromEntries(Object.entries(a.actuators).map(([k,v])=>[k,lerp(v,b.actuators[k],high)]));
    return sample(state,controls);
  }

  function sample(state,controls){
    const air=calibratedAirLoads(bench.air,state,{...model.environment,auditWingWake:true},controls);
    const wheels=wheelContactLoads(bench.gearProfile.gear,state).contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}));
    return {wheels,totalWheelNormalN:wheels.reduce((sum,w)=>sum+w.normalN,0),
      meanInnerWakeMs:(air.installation.wingWakeAudit?.innerAxialAreaMsM2??0)/area};
  }
}

function bracket(outcomes,condition){
  const first=outcomes.findIndex(p=>p.outcomes.every(condition));
  if(first<=0)return null;
  const past=outcomes.slice(0,first).findLast(p=>p.outcomes.every(x=>!condition(x)&&x!=='no-confirmed-separation'));
  if(!past)return null;
  return {lastQuiet:past.level,firstEarly:outcomes[first].level,
    monotonicAcrossTestedLevels:outcomes.slice(first).every(p=>p.outcomes.every(condition))};
}

function summarize(cases,rows){
  return [...new Set(cases.map(key))].map(id=>{
    const group=rows.filter(r=>key(r)===id);
    const pairs=[...new Set(group.map(r=>r.level))].sort((a,b)=>a-b).map(level=>{
      const runs=group.filter(r=>r.level===level).sort((a,b)=>b.step-a.step);
      assert.deepEqual(runs.map(r=>r.step),[.0005,.00025]);
      const [a,b]=runs;
      return {level,outcomes:runs.map(r=>r.outcome),agrees:a.outcome===b.outcome,
        deltaSeparationMs:a.allWheelSeparation&&b.allWheelSeparation?
          Math.abs(a.allWheelSeparation.airspeedMs-b.allWheelSeparation.airspeedMs):null,
        meanWake10p75Ms:runs.map(r=>r.at10p75?.meanInnerWakeMs??null),
        totalWheelLoad10p75N:runs.map(r=>r.at10p75?.totalWheelNormalN??null)};
    });
    return {mode:group[0].mode,schedule:group[0].schedule,pairs,
      beforeCommand:bracket(pairs,x=>x==='before-command'),
      beforeEstablishedRotation:bracket(pairs,early)};
  });
}

async function main(){
  const [directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the trainer span-search directory.');
  const endpoints=readRepo(endpointsPath);
  assert.equal(endpoints.rotationTriggerMs,rotationTriggerMs);
  assert.equal(endpoints.clearanceDistanceToleranceM,toleranceM);
  assert.equal(endpoints.problem4Closed,false);
  for(const [file,hash] of Object.entries(endpoints.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const sources=new Set([...Object.keys(endpoints.sourceSha256),endpointsPath,
    'scripts/stage-trainer-wing-wake-bounds.mjs','scripts/verify-trainer-wing-wake-onset.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const cases=endpoints.runs.filter(r=>r.name==='lower');
  assert.equal(cases.length,8);
  const archived=endpoints.runs.map(r=>({...r,level:r.name==='lower'?0:1,outcome:observedPhase(r),at10p75:{
    meanInnerWakeMs:r.matched[10.75].wingMeanPropwashMs,totalWheelNormalN:r.matched[10.75].totalWheelNormalN,
  }}));
  assert.ok(archived.every(r=>r.level===0?r.outcome==='after-established-rotation':r.outcome==='before-command'));
  const {baselineChecks,tested,refinement}=await withTrainerRuntime('trainer-wing-wake-onset-',wingWakePatches,async runtime=>{
    stage(runtime);
    const checkpoints=new Map();
    const launch=(reference,level,verify=false)=>new Promise((resolve,reject)=>{
      const profiles=endpoints.profiles[reference.schedule.startMs===6?0:1];
      const bound=interpolateBound(profiles,level);
      const at=wingWakeBoundAt(bound,10.9,null);
      assert.equal(at.weight,1);
      assert.ok(Math.abs(at.momentumFraction-bound.momentumFraction)<1e-14);
      const checkpointKey=key(reference)+'/'+reference.step;
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,reference,bound,level,verify,
        checkpoint:checkpoints.get(checkpointKey)}});
      worker.once('message',({result,checkpoint})=>{
        checkpoints.set(checkpointKey,checkpoint);
        resolve(result);
      });
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Wake onset replay worker exited '+code));});
    });
    const tested=[];
    const [baselineChecks,middle]=await Promise.all([
      Promise.all([launch(archived.find(r=>r.level===0&&r.step===.0005),0,true),
        launch(archived.find(r=>r.level===1&&r.step===.00025),1,true)]),
      Promise.all(cases.map(c=>launch(c,.5))),
    ]);
    tested.push(...middle);
    for(const level of initialLevels.filter(v=>v!==.5))tested.push(...await Promise.all(cases.map(c=>launch(c,level))));
    const baseline=summarize(cases,[...archived,...tested]);
    const newLevels=new Map(baseline.filter(s=>s.beforeCommand).map(s=>{
      const {lastQuiet,firstEarly}=s.beforeCommand;
      return [key(s),(lastQuiet+firstEarly)/2];
    }));
    const refinement=await Promise.all(cases.filter(c=>newLevels.has(key(c))).map(c=>launch(c,newLevels.get(key(c)))));
    return {baselineChecks,tested,refinement};
  });
  assert.equal(tested.length,24);
  const summary=summarize(cases,[...archived,...tested,...refinement]);
  const report={schemaVersion:1,rotationTriggerMs,clearanceDistanceToleranceM:toleranceM,problem4Closed:false,trainerValidated:false,
    clearanceRetested:false,scope:'Stop at first all-wheel separation. Blend fractions linearly between the archived thrust-input and wake-momentum endpoints together, for the main wing only.',
    initialLevels,baselineChecks,runs:[...tested,...refinement],summary,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({summary:summary.map(s=>({mode:s.mode,schedule:s.schedule,beforeCommand:s.beforeCommand,
    beforeEstablishedRotation:s.beforeEstablishedRotation}))}));
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
