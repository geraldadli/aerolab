import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageWingWakeBounds,wingWakePatches} from './stage-trainer-wing-wake-bounds.mjs';
import {runwayWeightN} from './stage-trainer-field-conditions.mjs';
import {stageUphillStart} from './stage-trainer-uphill-start.mjs';

const referencePath='docs/trainer-350w-pitch-offset-043.json';
const gustReferencePath='docs/trainer-gust-verification.json';
const gradeReferencePath='docs/trainer-350w-uphill-start-verification.json';
const pitchRunner='scripts/test-trainer-rotation-wheel-load-pitch.mjs';
const reportPath='docs/trainer-350w-current-gust-grade.json';
const pitchBiasDeg=.043,rotationTriggerMs=11,clearanceToleranceM=.05,observationEndS=15;
const readRepo=file=>read(path.join(repo,file));

async function stagePitch(runtime,expectedHash){
  const sourcePath=path.join(repo,pitchRunner);
  assert.equal(fileHash(sourcePath),expectedHash);
  const fileUrl=pathToFileURL(sourcePath);
  const source=readFileSync(sourcePath,'utf8').replace(/\r\n/g,'\n').trimEnd();
  const dispatch='if(isMainThread)await main();\nelse parentPort.postMessage(await replay(workerData));';
  assert.ok(source.endsWith(dispatch));
  const library=source.slice(0,-dispatch.length)
    .replace(/from '(\.\/[^']+)'/g,(_,specifier)=>"from '"+new URL(specifier,fileUrl).href+"'")
    +'export {stagePitchReplay};';
  const {stagePitchReplay}=await import('data:text/javascript;base64,'+Buffer.from(library).toString('base64'));
  stagePitchReplay(runtime);
}

function stageGustAndGrade(runtime){
  // Keep the existing gust waveform and runway-frame gravity calculation.
  writeFileSync(path.join(runtime,'runway-weight.js'),'export '+runwayWeightN.toString()+'\n');
  const gustImport="import {createGustWind,windDuringGust} from './gust-wind.js';\n";
  edit('calm-takeoff.js',gustImport+"import {runwayWeightN} from './runway-weight.js';\n",[
    ["'groundPitchBiasDeg'].includes(key)","'groundPitchBiasDeg','fieldConditions'].includes(key)"],
    ['groundPitchBiasDeg=0}=options;','groundPitchBiasDeg=0,fieldConditions=null}=options;'],
    ['  const model=freeze({version:', '  const weightWorldN=runwayWeightN(bench.body.massKg*bench.gravityMs2,fieldConditions?.grade??0);\n  const model=freeze({fieldConditions,weightWorldN,version:'],
    ["'stopAfter','takeoffCrosswindMs'].includes(key)","'stopAfter','takeoffCrosswindMs','gustWind'].includes(key)"],
    ["stopAfter='liftoff',takeoffCrosswindMs=0}=options;","stopAfter='liftoff',takeoffCrosswindMs=0,gustWind=null}=options;"],
    ['  const windy=takeoffCrosswindMs!==0;', '  const gust=gustWind===null?null:createGustWind(gustWind);\n  const windAt=timeS=>windDuringGust(environment,gust,timeS);\n  const windy=takeoffCrosswindMs!==0;'],
    ['    const v=snapshot(model,s,actuators,environment,noseSteeringRad);','    const local=windAt(s.timeS),v=snapshot(model,s,actuators,local,noseSteeringRad);'],
    ['state:s,actuators,command,noseSteeringRad,actuatorStatus:', 'state:s,actuators,command,noseSteeringRad,...(gust?{windWorldMs:local.windWorldMs}:{}),actuatorStatus:'],
    ['const before=snapshot(model,s,actuators,environment,noseSteeringRad);','const tickAir=windAt(startTime),before=snapshot(model,s,actuators,tickAir,noseSteeringRad);'],
    ['commandForEnvironment(model,s,actuators,phase,null,environment,handoff,noseSteeringRad);','commandForEnvironment(model,s,actuators,phase,null,tickAir,handoff,noseSteeringRad);'],
    ['        let air;', '        const stageAir=windAt(stage.timeS);\n        let air;'],
    ['calibratedAirLoads(model.bench.air,stage,environment,achieved)','calibratedAirLoads(model.bench.air,stage,stageAir,achieved)'],
    ['propulsionLoads(model.propulsion,stage,environment,achieved.throttle)','propulsionLoads(model.propulsion,stage,stageAir,achieved.throttle)'],
    ['forceWorldN:[0,0,model.bench.body.massKg*model.bench.gravityMs2]','forceWorldN:model.weightWorldN'],
    ['const now=snapshot(model,s,actuators,environment,noseSteeringRad);','const now=snapshot(model,s,actuators,windAt(s.timeS),noseSteeringRad);'],
  ]);
  edit('calm-climb.js',gustImport,[
    ["'climbCrosswindMs','takeoffCrosswindMs'].includes(k)","'climbCrosswindMs','takeoffCrosswindMs','gustWind'].includes(k)"],
    ['takeoffCrosswindMs=0,observationEndS=', 'takeoffCrosswindMs=0,gustWind=null,observationEndS='],
    ['maxSubstepS,takeoffCrosswindMs});','maxSubstepS,takeoffCrosswindMs,gustWind});'],
    ['  const t=model.takeoff,bench=t.bench,m=model.mission,dt=t.controller.periodS;', '  const t=model.takeoff,bench=t.bench,m=model.mission,dt=t.controller.periodS;\n  const gust=gustWind===null?null:createGustWind(gustWind);\n  const windAt=timeS=>windDuringGust(environment,gust,timeS);'],
    ["      const guidance=climbGuidance(model,s,integrals,environment),initialCommand=takeoffCommand(t,s,actuators,'airborne',guidance,environment,baseline.rotation.timeS);","      const tickAir=windAt(start);\n      const guidance=climbGuidance(model,s,integrals,tickAir),initialCommand=takeoffCommand(t,s,actuators,'airborne',guidance,tickAir,baseline.rotation.timeS);"],
    ['refineClimbLateralCommand(bench,s,environment,actuators,guidedCommand)','refineClimbLateralCommand(bench,s,tickAir,actuators,guidedCommand)'],
    ['        const air=calibratedAirLoads(bench.air,stage,environment,achieved),prop=propulsionLoads(t.propulsion,stage,environment,achieved.throttle);',
      '        const stageAir=windAt(stage.timeS);\n        const air=calibratedAirLoads(bench.air,stage,stageAir,achieved),prop=propulsionLoads(t.propulsion,stage,stageAir,achieved.throttle);'],
    ['const f=flight(model,stage,environment);','const f=flight(model,stage,stageAir);'],
    ['forceWorldN:[0,0,bench.body.massKg*bench.gravityMs2]','forceWorldN:t.weightWorldN'],
    ['const f=flight(model,s,environment),clearance=','const sampleAir=windAt(s.timeS),f=flight(model,s,sampleAir),clearance='],
    ['flight(model,trace.at(-1).state,environment).gammaDeg','flight(model,trace.at(-1).state,tickAir).gammaDeg'],
    ["phase:'climb',state:s,actuators,command,guidanceIntegrals:","phase:'climb',state:s,actuators,command,...(gust?{windWorldMs:sampleAir.windWorldMs}:{}),guidanceIntegrals:"],
    ['air:calibratedAirLoads(bench.air,s,environment,actuators),propulsion:propulsionLoads(t.propulsion,s,environment,actuators.throttle)',
      'air:calibratedAirLoads(bench.air,s,sampleAir,actuators),propulsion:propulsionLoads(t.propulsion,s,sampleAir,actuators.throttle)'],
  ]);
  stageUphillStart(runtime);

  function edit(name,imports,replacements){
    const file=path.join(runtime,name);
    let source=readFileSync(file,'utf8').replace(/\r\n/g,'\n');
    for(const [before,after] of replacements){
      assert.equal(source.split(before).length,2,name+' insertion point changed: '+before);
      source=source.replace(before,after);
    }
    writeFileSync(file,imports+source);
  }
}

async function replay({runtime,files,config,reference,nominal,scenario}){
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,interpolateSiteState,prepareCollisionGeometry,checkSitePose},
    {airRelativeVelocityBody},{ACTUATOR_LIMITS},{assessPathRecovery}]=await Promise.all([
    'trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','flight-site','rigid-body','flight-actuators','path-recovery'
  ].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const {mode,step,airStepS,schedule,bound}=reference;
  const bench=createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const fieldConditions={grade:scenario.grade??0,brakeStart:scenario.brakeStart??false};
  const model=createCalmClimb(bench,{...config,powerLimitW:350,lateThrottle:schedule,sideslipBlendS:1.10,groundRudderEnableMs:.5,
    groundPitchBiasDeg:pitchBiasDeg,fieldConditions,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,stabilizeClimbLimit:true,
    groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),
      swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode,wingWakeBound:bound}});
  assert.equal(model.takeoff.controller.rotationSpeedMs,rotationTriggerMs);
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.deepEqual(model.takeoff.weightWorldN,runwayWeightN(bench.body.massKg*bench.gravityMs2,fieldConditions.grade));
  const gust= scenario.id==='rotation-headwind'?
    {...scenario.gustWind,startS:nominal.ground.rotation.timeS-scenario.gustWind.durationS/2}:scenario.gustWind??null;
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,observationEndS,gustWind:gust});
  const {baseline,trace,envelope,clearanceEvent}=run;
  const first=trace[0],end=trace.at(-1);
  const site=createFlightSite(),geometry=prepareCollisionGeometry(envelope),obstacle=site.obstacles[0];
  const siteResult=trace.length>1?assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok}):null;
  const passage=siteResult?.passages[0];
  const recordedM=clearanceEvent?.positionWorldM[0]??null;
  const interpolatedM=crossing(clearanceEvent?.timeBracketS,state=>aircraftClearance(envelope,state,15).cleared);
  const obstacleExitM=crossing(passage?.passed?passage.timeBracketS:null,state=>checkSitePose(geometry,site,state).bounds.min[0]>obstacle.maxWorldM[0]+site.contactMarginM);
  const holdS=clearanceEvent?run.state.timeS-clearanceEvent.timeBracketS[1]:null;
  const rotation=baseline.rotation;
  const wheelsAtRotation=rotation?trace.find(row=>row.timeS===rotation.timeS).contacts.map(({id,normalN,gapM})=>({id,normalN,gapM})):null;
  const mains=wheelsAtRotation?.filter(w=>w.id.startsWith('main'));
  const bothMainLoaded=!!(mains?.length===2&&mains.every(w=>w.normalN>0)&&
    !baseline.events.some(e=>e.type==='unload'&&e.wheel.startsWith('main')&&e.phase==='accelerate'));
  const gustEndS=gust?gust.startS+gust.durationS:null;
  const recovery=gust?assessPathRecovery({...run,disturbance:{endS:gustEndS}}):null;
  const activePhases=gust?[...new Set(trace.filter(row=>row.timeS>gust.startS&&row.timeS<gustEndS).map(row=>row.phase))]:[];
  let airborneSaturationSamples=0;
  for(let i=0;i<trace.length;i++){
    const row=trace[i],prev=trace[i-1],dt=prev?row.timeS-prev.timeS:0;
    assert.equal(row.timeS,row.state.timeS);
    if(prev)assert.ok(dt>0&&dt<=.01000001);
    const fraction=gust?(row.timeS-gust.startS)/gust.durationS:0;
    const pulse=fraction>0&&fraction<1?Math.sin(Math.PI*fraction)**2:0;
    const expected=gust?gust.peakWorldMs.map(value=>value*pulse):[0,0,0];
    const wind=row.windWorldMs??[0,0,0];
    assert.ok(wind.every((value,j)=>Math.abs(value-expected[j])<5e-14));
    const relative=airRelativeVelocityBody(row.state,wind);
    const [,q,r]=row.state.angularVelocityBodyRadS,[,y,z]=model.takeoff.propulsion.offsetBodyM;
    assert.ok(Math.abs(row.airspeedMs-Math.hypot(...relative))<1e-12);
    assert.ok(Math.abs(row.propulsion.axialAirspeedMs-Math.max(0,relative[0]+q*z-r*y))<1e-12);
    for(const [axis,limit] of Object.entries(ACTUATOR_LIMITS)){
      const value=row.actuators[axis];
      assert.ok(Number.isFinite(value)&&value>=limit.min&&value<=limit.max);
      if(prev)assert.ok(Math.abs(value-prev.actuators[axis])<=limit.rate*dt+1e-8);
    }
    if(row.phase==='climb'&&Object.values(row.actuatorStatus?.saturated??{}).some(Boolean))airborneSaturationSamples++;
  }
  const held=trace.filter(row=>row.command?.brakeHeld);
  if(fieldConditions.brakeStart){
    assert.ok(held.length);
    for(const [i,row] of held.entries()){
      assert.equal(row,trace[i+1]);
      assert.deepEqual(row.state.positionWorldM,first.state.positionWorldM);
      assert.deepEqual(row.state.velocityWorldMs,first.state.velocityWorldMs);
      assert.ok(row.actuators.throttle>trace[i].actuators.throttle&&row.energyWh>trace[i].energyWh);
    }
  }
  if(scenario.id==='standard-control'){
    assert.deepEqual(rotation,nominal.ground.rotation);
    assert.deepEqual(wheelsAtRotation,nominal.ground.wheelsAtRotation);
    assert.equal(interpolatedM,nominal.finish.interpolatedM);
    assert.equal(obstacleExitM,nominal.finish.obstacleExitM);
  }
  const fullClearance=!!(run.ok&&run.fullyCalibrated&&run.sustained&&run.clearance.cleared&&siteResult?.ok&&
    obstacleExitM!==null&&holdS>=model.mission.clearanceHoldS-1e-8);
  const passed=!!(baseline.ok&&rotation?.airspeedMs>=rotationTriggerMs&&bothMainLoaded&&fullClearance&&
    (!scenario.phase||activePhases.includes(scenario.phase))&&(!recovery||recovery.accepted)&&airborneSaturationSamples===0);
  const rejected=baseline.rejectedAirStage??run.rejectedClimbState;
  const stop=rejected?.state??run.state;
  const result={id:scenario.id,mode,step,airStepS,gust,fieldConditions,activePhases,passed,reason:run.reason,
    rotation,rotationEstablished:baseline.rotationEstablished,bothMainLoaded,lightestMainN:mains?Math.min(...mains.map(w=>w.normalN)):null,
    liftoff:baseline.liftoff,brakeHeldS:held.at(-1)?.timeS??null,releasePowerW:held.at(-1)?.propulsion.electricalPowerW??null,
    fullClearance,recordedM,interpolatedM,obstacleExitM,holdS,siteStatus:siteResult?.status??'incomplete',siteFailure:siteResult?.failure??null,
    nominalClearanceM:nominal.finish.interpolatedM,pathRecovered:recovery?.accepted??null,settleAfterGustS:recovery?.settleTimeS??null,
    airborneSaturationSamples,stop:{timeS:stop.timeS,positionWorldM:stop.positionWorldM},lastRecordedTimeS:end.timeS};
  console.log(JSON.stringify({id:result.id,mode,step,passed,reason:run.reason,clearanceM:interpolatedM,
    lightestMainN:result.lightestMainN,settleAfterGustS:result.settleAfterGustS,stop:result.stop}));
  return result;

  function crossing(bracket,predicate){
    if(!bracket)return null;
    const i=trace.findIndex(row=>row.timeS===bracket[1]);
    assert.ok(i>0);
    const a=trace[i-1].state,b=trace[i].state;
    assert.ok(!predicate(a)&&predicate(b));
    let low=0,high=1;
    for(let k=0;k<40;k++){
      const mid=(low+high)/2;
      if(predicate(interpolateSiteState(a,b,mid)))high=mid;
      else low=mid;
    }
    return interpolateSiteState(a,b,high).positionWorldM[0];
  }
}

async function main(){
  const [directory,output=reportPath]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const archive=readRepo(referencePath),gustArchive=readRepo(gustReferencePath),gradeArchive=readRepo(gradeReferencePath);
  assert.deepEqual([archive.pitchBiasDeg,archive.groundRudderEnableMs,archive.sideslipBlendS,
    archive.rotationTriggerMs,archive.clearanceDistanceToleranceM,archive.problem4Closed],[.043,.5,1.10,11,.05,false]);
  assert.ok(archive.passes&&gustArchive.passed&&gradeArchive.accepted);
  for(const [file,hash] of Object.entries(archive.sourceSha256))assert.equal(fileHash(path.join(repo,file)),hash,file);
  const {files}=trainerResearchInputs(directory);
  const calm=readRepo('docs/trainer-350w-main-wheel-clearance.json');
  const bench=readRepo('docs/trainer-350w-bench-power-replays.json'),forward=readRepo('docs/trainer-350w-forward-propeller-replays.json'),
    installed=readRepo('docs/trainer-350w-installed-power.json'),power=readRepo('docs/trainer-350w-power-coverage.json'),
    centerline=readRepo('docs/trainer-350w-centerline-verification.json');
  const config={centerlineGuidance:{...centerline.guidance,noseWheel:true},
    benchPower:{table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
      blend:bench.benchPower.blend,forward:forward.data.maps}};
  const scenarios=[{id:'standard-control'},...gustArchive.cases.map(({id,phase,gustWind})=>({id,phase,gustWind})),
    {id:'downhill',grade:-gradeArchive.grade},{id:'uphill-braked',grade:gradeArchive.grade,brakeStart:true},
    {id:'uphill-unbraked',grade:gradeArchive.grade,expectedRejection:true},
    {id:gustArchive.unsupported.id,gustWind:gustArchive.unsupported.gustWind,expectedRejection:true}];
  assert.equal(scenarios.length,12);
  assert.ok(scenarios.filter(s=>s.phase).every(s=>s.gustWind));
  const jobs=scenarios.flatMap(scenario=>calm.runs.map(reference=>{
    const nominal=archive.runs.find(p=>p.mode===reference.mode&&p.step===reference.step&&p.wind===0);
    assert.ok(nominal?.passes);
    return {scenario,reference,nominal};
  }));
  const runs=await withTrainerRuntime('trainer-current-gust-grade-',wingWakePatches,async runtime=>{
    stageWingWakeBounds(runtime);
    await stagePitch(runtime,archive.sourceSha256[pitchRunner]);
    stageGustAndGrade(runtime);
    let next=0;
    const output=Array(jobs.length);
    await Promise.all(Array.from({length:12},async ()=>{
      while(next<jobs.length){
        const i=next++;
        output[i]=await new Promise((resolve,reject)=>{
          const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,config,...jobs[i]}});
          worker.once('message',resolve);
          worker.once('error',reject);
          worker.once('exit',code=>{if(code!==0)reject(new Error('Gust/grade worker exited '+code));});
        });
      }
    }));
    return output;
  });
  assert.equal(runs.length,48);
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.id===a.id&&r.mode===a.mode&&r.step===.00025);
    assert.ok(b);
    const distances=['recordedM','interpolatedM','obstacleExitM'];
    const differencesM=Object.fromEntries(distances.map(key=>[key,a[key]!==null&&b[key]!==null?Math.abs(a[key]-b[key]):null]));
    const clearanceWithinTolerance=Object.values(differencesM).every(delta=>delta!==null&&delta<=clearanceToleranceM);
    const sameFailure=a.reason===b.reason&&a.siteStatus===b.siteStatus&&a.siteFailure?.boundary===b.siteFailure?.boundary;
    return {id:a.id,mode:a.mode,differencesM,clearanceWithinTolerance,stepsAgree:a.passed===b.passed&&sameFailure,
      passed:a.passed&&b.passed&&clearanceWithinTolerance};
  });
  const expectedRejections=scenarios.filter(s=>s.expectedRejection).map(s=>{
    const rows=runs.filter(r=>r.id===s.id);
    return {id:s.id,rejected:rows.every(r=>!r.fullClearance&&
      (s.id==='uphill-unbraked'?/reverse|backward/i.test(r.reason??''):/outside|calibrat/i.test(r.reason??''))),
      reasons:[...new Set(rows.map(r=>r.reason))]};
  });
  const portfolio=Object.fromEntries(scenarios.filter(s=>!s.expectedRejection).map(s=>
    [s.id,comparisons.filter(c=>c.id===s.id).every(c=>c.passed)]));
  const sources=new Set([...Object.keys(archive.sourceSha256),referencePath,gustReferencePath,gradeReferencePath,
    'simulation/runtime/gust-wind.js','simulation/runtime/path-recovery.js','scripts/stage-trainer-field-conditions.mjs',
    'scripts/stage-trainer-uphill-start.mjs','scripts/verify-trainer-current-gust-grade.mjs']);
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,pitchBiasDeg,rotationTriggerMs,
    clearanceDistanceToleranceM:clearanceToleranceM,groundRudderEnableMs:.5,sideslipBlendS:1.10,referencePath,
    scenarios,runs,comparisons,expectedRejections,portfolio,passes:Object.values(portfolio).every(Boolean)&&expectedRejections.every(x=>x.rejected),
    sourceSha256:Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(path.resolve(repo,output),JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({portfolio,expectedRejections,passes:report.passes}));
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
