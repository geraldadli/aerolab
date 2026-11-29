import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';

const endpointPath='docs/trainer-350w-wing-wake-bound-replays.json';
const onsetPath='docs/trainer-350w-wing-wake-onset.json';
const clearancePath='docs/trainer-350w-wing-wake-clearance.json';
const outputPath='docs/trainer-350w-main-wheel-load.json';
const rotationTriggerMs=11;
const clearanceToleranceM=.05;
const initialLevels=[.20,.15,.10];
const readRepo=file=>read(path.join(repo,file));
const lerp=(a,b,f)=>a+(b-a)*f;
const isMain=id=>id.startsWith('main-');
const loadIds=['main-left','main-right'];

function stage(runtime){
  stageWingWakeBounds(runtime);
  const file=path.join(runtime,'calm-takeoff.js');
  let source=readFileSync(file,'utf8');
  const edits=[
    ["'stopAfter','takeoffCrosswindMs'].includes(key)","'stopAfter','takeoffCrosswindMs','resume'].includes(key)"],
    ["stopAfter='liftoff',takeoffCrosswindMs=0}=options;", "stopAfter='liftoff',takeoffCrosswindMs=0,resume=null}=options;"],
    ["!['acceleration','rotation','liftoff'].includes(stopAfter)","!['acceleration','rotation','liftoff','first-separation'].includes(stopAfter)"],
    ['  let noseSteeringRad=0;', `  let noseSteeringRad=0;
  if(resume)({state:s,actuators,energyWh,noseSteeringRad}=resume);`],
    ['for(let tick=0;tick<Math.floor(maxTimeS/model.controller.periodS);tick++){',
      'for(let tick=resume?Math.round(s.timeS/model.controller.periodS):0;tick<Math.floor(maxTimeS/model.controller.periodS);tick++){'],
    ['      record(command,ramp);', `      record(command,ramp);
      if(stopAfter==='first-separation'&&liftoff){completed=true;break;}`],
  ];
  for(const [before,after] of edits){
    assert.equal(source.split(before).length,2,'Changed main-wheel audit insertion point');
    source=source.replace(before,after);
  }
  writeFileSync(file,source);
}

function interpolateBound({lower,upper},level){
  return {momentumFraction:lerp(lower.momentumFraction,upper.momentumFraction,level),
    thrustRatioKnots:lower.thrustRatioKnots.map(({speedMs,ratio},i)=>{
      assert.equal(speedMs,upper.thrustRatioKnots[i].speedMs);
      return {speedMs,ratio:lerp(ratio,upper.thrustRatioKnots[i].ratio,level)};
    })};
}

async function replay({runtime,files,config,reference,profiles,checkpoint,prefixUnload,levels}){
  const load=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{wheelContactLoads},{eulerFromQuaternion}]
    =await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','wheel-contact','rigid-body'].map(load));
  const {mode,step,schedule}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const table={...readRepo('simulation/data/trainer-installation-v1.json'),
    swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')};
  const groundEffectTable=readRepo('simulation/data/trainer-ground-effect-v1.json');
  const results=[];
  for(const level of levels){
    const bound=interpolateBound(profiles,level);
    const model=createCalmTakeoff(bench,{...config,powerLimitW:350,lateThrottle:schedule,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,
      groundEffectTable,installationTable:table,installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',
        wingSwirl:'section',swirlTorqueFraction:.54,tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound}});
    assert.equal(model.controller.rotationSpeedMs,rotationTriggerMs);
    assert.equal(model.propulsion.deliveredPowerLimitW,325);
    const run=runCalmTakeoff(model,{maxSubstepS:step,maxTimeS:4.5,stopAfter:'first-separation',resume:checkpoint});
    const {rotation,rotationEstablished}=run;
    if(!checkpoint){
      assert.equal(level,.25);
      assert.ok(run.trace[0].contacts.filter(w=>isMain(w.id)).every(w=>w.normalN>0));
      const row=run.trace.find(r=>r.phase==='accelerate'&&r.airspeedMs>=9.2);
      assert.ok(row&&row.airspeedMs<9.4&&row.propulsion.axialAirspeedMs<9.4&&row.contacts.every(w=>w.normalN>0));
      const {state,actuators,energyWh,noseSteeringRad}=row;
      checkpoint={state,actuators,energyWh,noseSteeringRad};
      prefixUnload=run.events.filter(e=>isMain(e.wheel)&&e.type==='unload'&&e.timeBracketS[1]<=state.timeS+1e-10).map(wheelEvent);
    }
    const beforeCommand=e=>e.type==='unload'&&isMain(e.wheel)&&e.phase==='accelerate'&&e.timeBracketS[1]<=(rotation?.timeS??Infinity)+1e-10;
    const mainUnloadBeforeCommand=[...prefixUnload,...run.events.filter(e=>beforeCommand(e)&&e.timeBracketS[1]>checkpoint.state.timeS+1e-10).map(wheelEvent)];
    const poseAt=event=>event?run.trace.find(r=>r.timeS===event.timeS):null;
    const atRotation=poseAt(rotation);
    const takingOff=run.liftoff||run.reason==='Uncommanded liftoff before rotation.';
    const separation=takingOff?run.events.findLast(e=>e.type==='separation'):null;
    if(separation)assert.ok(wheelContactLoads(bench.gearProfile.gear,separation.state).contacts.every(w=>w.normalN===0&&w.gapM>=0));
    const allWheelSeparation=separation?{...wheelEvent(separation),distanceM:separation.state.positionWorldM[0],
      pitchDeg:eulerFromQuaternion(separation.state.orientationBodyToWorld)[1]*180/Math.PI}:null;
    const wheelsAtRotation=atRotation?wheelRows(atRotation):null;
    const wheelsAtEstablishedRotation=rotationEstablished?wheelRows(poseAt(rotationEstablished)):null;
    const bothMainLoadedAtCommand=!!wheelsAtRotation&&wheelsAtRotation.filter(w=>isMain(w.id)).every(w=>w.normalN>0);
    const bothMainStayedLoaded=bothMainLoadedAtCommand&&mainUnloadBeforeCommand.length===0;
    if(rotation)assert.ok(atRotation&&rotation.airspeedMs>=rotationTriggerMs);
    if(level===.25){
      assert.deepEqual(rotation,reference.rotation);
      assert.deepEqual(rotationEstablished,reference.rotationEstablished);
      assert.deepEqual(run.liftoff,reference.firstLiftoffTick);
      assert.deepEqual(allWheelSeparation,reference.allWheelSeparation);
      assert.deepEqual(wheelsAtRotation,reference.atRotation.wheels);
    }
    const result={mode,step,schedule,level,bound,rotation,rotationEstablished,wheelsAtRotation,wheelsAtEstablishedRotation,
      mainUnloadBeforeCommand,bothMainLoadedAtCommand,bothMainStayedLoaded,allWheelSeparation,reason:run.reason};
    console.log(JSON.stringify({mode,step,level,main:wheelsAtRotation?.filter(w=>isMain(w.id)).map(w=>w.normalN),
      unloads:mainUnloadBeforeCommand.length,established:!!rotationEstablished,liftoff:allWheelSeparation?.airspeedMs,reason:run.reason}));
    results.push(result);
  }
  return {results,checkpoint,prefixUnload};

  function wheelEvent(event){
    return {phase:event.phase,id:event.wheel,bracketS:event.timeBracketS,airspeedMs:Math.hypot(...event.state.velocityWorldMs)};
  }
  function wheelRows(row){
    return row.contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}));
  }
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the trainer span-search directory.');
  const endpoints=readRepo(endpointPath),onset=readRepo(onsetPath),clearance=readRepo(clearancePath);
  for(const r of [endpoints,onset,clearance]){
    assert.equal(r.rotationTriggerMs,rotationTriggerMs);
    assert.equal(r.clearanceDistanceToleranceM,clearanceToleranceM);
    assert.equal(r.problem4Closed,false);
    for(const [file,hash] of Object.entries(r.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  }
  const filesWithHashes=new Set([...Object.keys(clearance.sourceSha256),endpointPath,onsetPath,clearancePath,
    'scripts/verify-trainer-main-wheel-load.mjs']);
  const sourceSha256=Object.fromEntries([...filesWithHashes].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const prior=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:prior.benchPower.blend,forward:forward.data.maps}};
  const references=onset.runs.filter(r=>r.level===.25&&r.schedule.startMs===6.5);
  assert.equal(references.length,4);
  assert.ok(references.every(r=>r.outcome==='after-established-rotation'));
  const profiles=endpoints.profiles[1];
  const {runs,extraLevel}=await withTrainerRuntime('trainer-main-wheel-load-',wingWakePatches,async runtime=>{
    stage(runtime);
    const runBatch=(levels,seeds=[])=>Promise.all(references.map((reference,i)=>new Promise((resolve,reject)=>{
      const seed=seeds[i];
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,reference,profiles,levels,
        checkpoint:seed?.checkpoint,prefixUnload:seed?.prefixUnload}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Main-wheel replay worker exited '+code));});
    })));
    const initial=await runBatch([.25,...initialLevels]);
    const results=initial.flatMap(r=>r.results);
    const highest=initialLevels.find(level=>results.filter(r=>r.level===level)
      .every(r=>r.bothMainStayedLoaded&&r.rotationEstablished&&r.allWheelSeparation));
    // One midpoint tightens the ceiling after the shared sweep. The known
    // lower endpoint at 0% also supplies a lower test when all three fail.
    const earlier=.25;
    const index=initialLevels.indexOf(highest);
    const extraLevel=highest===undefined?.05:(highest+(initialLevels[index-1]??earlier))/2;
    const refinement=await runBatch([extraLevel],initial);
    return {runs:[...results,...refinement.flatMap(r=>r.results)],extraLevel};
  });
  assert.equal(runs.length,20);
  const summary=[...new Set(runs.map(r=>r.level))].sort((a,b)=>b-a).map(level=>{
    const group=runs.filter(r=>r.level===level);
    assert.equal(group.length,4);
    const minMainN=Math.min(...group.flatMap(r=>r.wheelsAtRotation?.filter(w=>loadIds.includes(w.id)).map(w=>w.normalN)??[]));
    return {level,loadedAtCommand:group.filter(r=>r.bothMainLoadedAtCommand).length,
      stayedLoaded:group.filter(r=>r.bothMainStayedLoaded).length,
      normalRotationAndLiftoff:group.filter(r=>r.rotationEstablished&&r.allWheelSeparation).length,
      minMainLoadN:Number.isFinite(minMainN)?minMainN:null};
  });
  const report={schemaVersion:1,powerLimitW:350,lateRollW:122.5,rotationTriggerMs,clearanceDistanceToleranceM:clearanceToleranceM,
    problem4Closed:false,trainerValidated:false,clearanceRetested:false,extraLevel,summary,runs,sourceSha256,
    scope:'Ground-roll wheel-load sensitivity with the 25% reference. Per-substep unload events are checked through the rotation command, then the run continues through first all-wheel separation.'};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({extraLevel,summary}));
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
