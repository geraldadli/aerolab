import assert from 'node:assert/strict';
import {copyFileSync,readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {stageBenchPower} from './stage-trainer-bench-power.mjs';
import {forwardPropellerPoint} from '../simulation/trainer-forward-propeller.mjs';

const priorPath='docs/trainer-350w-bench-power-replays.json';
const reportPath='docs/trainer-350w-forward-propeller-replays.json';
const powerPath='docs/trainer-350w-power-coverage.json';
const installedPath='docs/trainer-350w-installed-power.json';
const highRpmPath='docs/trainer-350w-high-rpm-propeller.json';
const centerlinePath='docs/trainer-350w-centerline-verification.json';
const modelPath='simulation/trainer-forward-propeller.mjs';
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];
const range=values=>values.length?[Math.min(...values),Math.max(...values)]:null;
const handoffS=.2;

function loadCurves(uiucDirectory,apcFile) {
  const files=[[5007,'apce_12x6_0632od_5007.txt'],[6044,'apce_12x6_0635od_6044.txt']];
  const sources=[];
  const load=(file,url)=> {
    sources.push({url,sha256:fileHash(file)});
    return readFileSync(file,'utf8').trim().split(/\r?\n/);
  };
  function positivePoints(rows) {
    const points=[...new Map(rows.filter(([,ct,cp])=>ct>0&&cp>0).map(row=>[row[0],row])).values()];
    assert.ok(points.length>2&&points.every((row,i)=>row.every(Number.isFinite)&&(!i||row[0]>points[i-1][0])));
    return points;
  }
  const uiuc=files.map(([rpm,name])=>{
    const [header,...lines]=load(path.join(uiucDirectory,name),'https://m-selig.ae.illinois.edu/props/volume-4/data/'+name);
    assert.match(header,/^J\s+CT\s+CP\s+eta/);
    return {rpm,points:positivePoints(lines.map(line=>line.trim().split(/\s+/).slice(0,3).map(Number)))};
  });
  const [part,version,dated,...lines]=load(apcFile,'https://www.apcprop.com/files/PER3_12x6E.dat');
  assert.match(part,/^12x6E\s/);
  assert.match(version,/v2022-0915/);
  const apc=[];
  let curve;
  for(const line of lines){
    const header=/PROP RPM\s*=\s*(\d+)/.exec(line);
    if(header){
      const rpm=Number(header[1]);
      curve=rpm>=4000&&rpm<=10000?{rpm,points:[]}:null;
      if(curve)apc.push(curve);
    }else if(curve&&/^\s*\d+\.\d+\s/.test(line)){
      const [,j,,ct,cp]=line.trim().split(/\s+/).map(Number);
      curve.points.push([j,ct,cp]);
    }
  }
  assert.deepEqual(apc.map(c=>c.rpm),[4000,5000,6000,7000,8000,9000,10000]);
  for(const c of apc)c.points=positivePoints(c.points);
  return {maps:{uiuc,apc},sources,apcVersion:version.trim(),apcDate:dated.trim()};
}

function stage(runtime){
  stageBenchPower(runtime);
  copyFileSync(path.join(repo,modelPath),path.join(runtime,'trainer-forward-propeller.js'));
  const file=path.join(runtime,'trainer-propulsion.js');
  const source=readFileSync(file,'utf8');
  const edits=[
    ["import {airRelativeVelocityBody}","import {forwardPropellerPoint} from './trainer-forward-propeller.js';\nimport {airRelativeVelocityBody}"],
    ['const known=new WeakSet();', `const known=new WeakSet();
const rotationTime=new WeakMap();
export function startForwardPropellerHandoff(model,timeS){rotationTime.set(model,timeS);}`],
    ['  const battery=model.pack?', `  const nominalShaftPowerW=electricalPowerW*model.motorEfficiency;
  const handoffS=model.benchPower?.handoffS;
  const phaseFraction=handoffS?Math.max(0,Math.min(1,(state.timeS-(rotationTime.get(model)??Infinity))/handoffS)):1;
  const phaseWeight=phaseFraction**2*(3-2*phaseFraction);
  const forward=phaseWeight&&model.benchPower?.forward?forwardPropellerPoint(model.benchPower.forward,axial,nominalShaftPowerW,rho,model.diameterM):null;
  const forwardWeight=phaseWeight*(forward?.weight??0);
  if(forward){
    rpm+=forwardWeight*(forward.rpm-rpm);
    thrust+=forwardWeight*(forward.thrustN-thrust);
    shaftPowerW+=forwardWeight*(nominalShaftPowerW-shaftPowerW);
    diskPowerW=thrust*(axial+induced(thrust));
    if(diskPowerW>shaftPowerW)throw new RangeError('Forward propeller momentum power exceeds shaft power.');
  }
  const battery=model.pack?`],
    ['return {benchWeight:', 'return {forwardWeight,measuredWeight:forwardWeight*(forward?.measuredWeight??0),benchWeight:'],
  ];
  function apply(text,[before,after]){
    assert.equal(text.split(before).length,2,'Missing or ambiguous forward-propeller insertion point');
    return text.replace(before,after);
  }
  writeFileSync(file,edits.reduce(apply,source));
  const takeoff=path.join(runtime,'calm-takeoff.js');
  const handoffEdits=[
    ['import {createTrainerPropulsion,propulsionLoads}', 'import {createTrainerPropulsion,propulsionLoads,startForwardPropellerHandoff}'],
    ['        handoff={timeS:s.timeS,', '        startForwardPropellerHandoff(model.propulsion,s.timeS);\n        handoff={timeS:s.timeS,'],
  ];
  writeFileSync(takeoff,handoffEdits.reduce(apply,readFileSync(takeoff,'utf8')));
}

function crossing(trace,bracket,interpolate,predicate){
  if(!bracket)return null;
  const index=trace.findIndex(row=>row.timeS===bracket[1]);
  assert.ok(index>0);
  const {state:a}=trace[index-1],{state:b}=trace[index];
  assert.ok(!predicate(a)&&predicate(b));
  let low=0,high=1;
  for(let i=0;i<40;i++){
    const middle=(low+high)/2;
    if(predicate(interpolate(a,b,middle)))high=middle;
    else low=middle;
  }
  return interpolate(a,b,high).positionWorldM[0];
}

async function replay({runtime,files,previous,benchPower,centerlineGuidance}){
  const modules=await Promise.all(['trainer-3d','calibrated-ground','calm-climb','aircraft-clearance','flight-site',
    'flight-actuators'].map(name=>import(pathToFileURL(path.join(runtime,name+'.js')).href)));
  const [{createTrainer3D},{createCalibratedGround},{createCalmClimb,runCalmClimb},{aircraftClearance},
    {createFlightSite,assessFlightSite,prepareCollisionGeometry,checkSitePose,interpolateSiteState},{ACTUATOR_LIMITS}]=modules;
  const {mode,step,airStepS,schedule}=previous;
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
  assert.equal(model.takeoff.propulsion.deliveredPowerLimitW,325);
  assert.equal(model.mission.planeHeightM,15);
  const run=runCalmClimb(model,{maxSubstepS:step,airStepS,stopAfter:'clearance',observationEndS:14});
  const {baseline,trace,clearanceEvent,envelope}=run;
  const onRotation=baseline.rotation?.timeS??Infinity;
  const firstAirborne=baseline.liftoff?.timeBracketS[1]??Infinity;
  const byPhase={rotation:[],climb:[]};
  for(const [i,row] of trace.entries()){
    const p=row.propulsion;
    assert.ok(p.electricalPowerW<=325+1e-9&&p.battery.voltageV>=13.2-1e-9);
    assert.ok(p.diskPowerW<=p.shaftPowerW&&Math.abs(p.diskPowerResidualW)<1e-8);
    assert.ok(Math.abs(p.shaftTorqueNm*p.rpm*Math.PI/30-p.shaftPowerW)<1e-8);
    if(p.axialAirspeedMs<=9.5)assert.equal(p.forwardWeight,0);
    if(benchPower.handoffS&&row.timeS<=onRotation)assert.equal(p.forwardWeight,0);
    if(row.phase==='climb')byPhase.climb.push(p);
    else if(row.timeS>=onRotation)byPhase.rotation.push(p);
    if(!i)continue;
    const prior=trace[i-1];
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      assert.ok(row.actuators[key]>=limit.min&&row.actuators[key]<=limit.max);
      assert.ok(Math.abs(row.actuators[key]-prior.actuators[key])<=limit.rate*(row.timeS-prior.timeS)+1e-8);
    }
  }
  const groundRoll=trace.filter(r=>r.propulsion.benchWeight>=1-1e-10&&r.propulsion.electricalPowerW>=325-1e-8&&r.propulsion.axialAirspeedMs<=9.5);
  assert.deepEqual(range(groundRoll.map(r=>r.propulsion.rpm)),previous.fullBenchAtCapRpm);
  const coverage=Object.fromEntries(Object.entries(byPhase).map(([key,samples])=>[key,{
    samples:samples.length,fullForward:samples.filter(p=>p.forwardWeight===1).length,
    withUiuc:samples.filter(p=>p.measuredWeight>0).length,maxUiucWeight:Math.max(0,...samples.map(p=>p.measuredWeight)),
    axialMs:range(samples.map(p=>p.axialAirspeedMs)),rpm:range(samples.map(p=>p.rpm)),
    motorW:range(samples.map(p=>p.electricalPowerW)),thrustN:range(samples.map(p=>p.thrustN)),
  }]));
  const site=createFlightSite(),geometry=prepareCollisionGeometry(envelope);
  const assessment=assessFlightSite(envelope,site,trace,{sourceRunOk:run.ok});
  const [obstacle]=site.obstacles,[passage]=assessment.passages;
  const near=obstacle.minWorldM[0]-site.contactMarginM,far=obstacle.maxWorldM[0]+site.contactMarginM;
  const overhead=assessment.samples.filter(s=>s.bounds.max[0]>=near&&s.bounds.min[0]<=far);
  const clearanceDistanceM=clearanceEvent?.positionWorldM[0]??null;
  const interpolatedDistanceM=crossing(trace,clearanceEvent?.timeBracketS,interpolateSiteState,
    state=>aircraftClearance(envelope,state,15).cleared);
  const obstaclePassDistanceM=crossing(trace,passage.passed?passage.timeBracketS:null,interpolateSiteState,
    state=>checkSitePose(geometry,site,state).bounds.min[0]>far);
  const rotationAndLiftoff=baseline.ok&&baseline.rotation?.airspeedMs>=11&&onRotation<firstAirborne;
  if(benchPower.handoffS&&baseline.rotation)assert.deepEqual(baseline.rotation,previous.rotation);
  const appliedInBothPhases=byPhase.rotation.some(p=>p.forwardWeight>0)&&coverage.climb.samples>0&&
    coverage.climb.fullForward===coverage.climb.samples;
  const result={variant:benchPower.handoffS?'rotation-handoff':'airspeed-blend',mode,step,airStepS,schedule,coverage,
    rotation:baseline.rotation,liftoff:baseline.liftoff,terminalAirspeedMs:Math.hypot(...run.state.velocityWorldMs),
    climb:run.sustained,solverOk:run.ok,reason:run.reason,siteStatus:assessment.status,siteFailure:assessment.failure,
    clearanceDistanceM,interpolatedDistanceM,obstaclePassDistanceM,
    previousDistanceM:previous.clearanceEvent.positionWorldM[0],terminalTimeS:run.state.timeS,terminalMinimumHeightM:run.clearance.minimumHeightM,
    minimumSampleOverheadMarginM:overhead.length?Math.min(...overhead.map(s=>s.minimumHeightM+obstacle.minWorldM[2])):null,
    storedEnergyWh:run.energyWh,rotationAndLiftoff,appliedInBothPhases,
    passed:rotationAndLiftoff&&appliedInBothPhases&&run.ok&&run.fullyCalibrated&&run.clearance.cleared&&
      assessment.ok&&obstaclePassDistanceM!==null};
  console.log(JSON.stringify(result));
  return result;
}

async function main(){
  const [directory,uiucDirectory,apcFile,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!apcFile)throw new Error('Provide the trainer search directory, UIUC directory and APC .dat file.');
  const prior=readRepo(priorPath),power=readRepo(powerPath),installed=readRepo(installedPath),centerline=readRepo(centerlinePath);
  assert.ok(prior.passes&&prior.rotationTriggerMs===11&&prior.clearanceDistanceToleranceM===.05&&prior.problem4Closed===false);
  for(const [file,digest] of Object.entries(prior.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  const sources=new Set([...Object.keys(prior.sourceSha256),priorPath,highRpmPath,modelPath,'scripts/verify-trainer-350w-forward-propeller.mjs']);
  const sourceSha256=Object.fromEntries([...sources].map(file=>[file,fileHash(path.join(repo,file))]));
  const {files}=trainerResearchInputs(directory);
  const data=loadCurves(uiucDirectory,apcFile);
  const point=(v,power)=>forwardPropellerPoint(data.maps,v,power,1.225,.3048);
  assert.equal(point(9.5,95),null);
  assert.equal(point(15,0),null);
  assert.equal(point(40,150),null);
  assert.equal(point(11,89.25).weight,1);
  assert.ok(point(11,89.25).measuredWeight>.9);
  assert.equal(point(15,130).measuredWeight,0);
  assert.ok(point(15,130).thrustN>0);
  const independentReference=readRepo(highRpmPath).digitized.find(series=>series.pwm===60).points.find(p=>p.speedMs===15);
  const independentComparison={reference:independentReference,apcAtSameShaftPower:point(15,independentReference.shaftW)};
  const benchPower={table:installed.measurements,pack:power.packs.find(p=>p.id==='more-sag'),limits:power.electrical,
    blend:prior.benchPower.blend,forward:data.maps};
  const centerlineGuidance={...centerline.guidance,noseWheel:true};
  const {airspeedBlend,runs}=await withTrainerRuntime('trainer-forward-propeller-',patches,async runtime=>{
    stage(runtime);
    const sweep=powerOptions=>Promise.all(prior.runs.map(previous=>new Promise((resolve,reject)=>{
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,previous,benchPower:powerOptions,centerlineGuidance}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Forward propeller replay worker exited '+code));});
    })));
    const airspeedBlend=await sweep(benchPower);
    const runs=await sweep({...benchPower,handoffS});
    return {airspeedBlend,runs};
  });
  assert.equal(airspeedBlend.length,8);
  assert.equal(runs.length,8);
  const metrics=['clearanceDistanceM','interpolatedDistanceM','obstaclePassDistanceM'];
  const comparisons=runs.filter(r=>r.step===.0005).map(a=>{
    const b=runs.find(r=>r.mode===a.mode&&r.schedule.startMs===a.schedule.startMs&&r.step===.00025);
    assert.ok(b);
    const differencesM=Object.fromEntries(metrics.map(key=>[key,a[key]===null||b[key]===null?null:Math.abs(a[key]-b[key])]));
    return {mode:a.mode,schedule:a.schedule,differencesM,passes:Object.values(differencesM).every(v=>v!==null&&v<=.05)};
  });
  assert.equal(comparisons.length,4);
  const passes=runs.every(r=>r.passed)&&comparisons.every(c=>c.passes);
  const report={schemaVersion:1,powerLimitW:350,deliveredPowerLimitW:325,rotationTriggerMs:11,clearanceDistanceToleranceM:.05,
    trainerValidated:false,problem4Closed:false,scope:'Offline calm-air departures. UIUC thrust and shaft-power data blended inside measured operating range; APC predictions elsewhere in the supported forward-flow range. Existing 85% motor efficiency and higher-sag electrical pack retained.',data,
    probe:{rotation:point(11,89.25),climb:point(15,130)},independentComparison,airspeedBlend,handoffS,runs,comparisons,passes,sourceSha256};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({passes,comparisons}));
  if(!passes)process.exitCode=1;
}

if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
