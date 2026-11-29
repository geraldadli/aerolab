import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,workerData,Worker} from 'node:worker_threads';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const highRpmPath='docs/trainer-350w-high-rpm-propeller.json';
const centerlinePath='docs/trainer-350w-centerline-verification.json';
const powerPath='docs/trainer-350w-power-coverage.json';
const scriptPath='scripts/benchmark-trainer-installed-power.mjs';
const outputPath='docs/trainer-350w-installed-power.json';
const readRepo=file=>read(path.join(repo,file));
const patches=[...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch','trainer-350w-liftoff.runtime.patch',
  'trainer-350w-centerline.runtime.patch'];

// Figure 11 light-green markers. Rows are [m/s, J, electrical power coefficient].
const electricalMarkers=[
  {pwm:60,points:[[5,.140365,.042418],[10,.280594,.042920],[15,.408939,.034058]]},
  {pwm:80,points:[[5,.113382,.044661],[10,.228182,.046187],[15,.337328,.044114]]},
  {pwm:90,points:[[5,.104732,.046886],[10,.210948,.048104],[15,.316507,.047773]]},
];
const range=(rows,key)=>[Math.min(...rows.map(r=>r[key])),Math.max(...rows.map(r=>r[key]))];
const keys=['rpm','ct','cq','ce'];
function interpolate(rows,key,fields,value){
  const i=rows.findIndex(row=>row[key]>=value);
  assert.ok(i>=0&&value>=rows[0][key],'Requested point is outside the measured bracket.');
  const a=rows[i];
  if(a[key]===value)return a;
  const b=rows[i-1],f=(value-b[key])/(a[key]-b[key]);
  return Object.fromEntries(fields.map(k=>[k,b[k]+(a[k]-b[k])*f]));
}

function combineMeasurements(digitized){
  return digitized.map(({pwm,points})=>({pwm,points:points.map(point=>{
    const [speedMs,j,ce]=electricalMarkers.find(row=>row.pwm===pwm).points.find(row=>row[0]===point.speedMs);
    assert.ok(Math.abs(j-(point.jT+point.jQ)/2)<.003,'Thrust, torque and electrical markers must refer to the same station.');
    return {...point,speedMs,jElectrical:j,ce};
  })}));
}

function electricalAtRpm(slice,rpm,density,diameter){
  const {ct,cq,ce}=interpolate(slice,'rpm',keys,rpm),n=rpm/60;
  const shaftTorqueNm=cq*density*n*n*diameter**5,shaftPowerW=shaftTorqueNm*2*Math.PI*n;
  const electricalPowerW=ce*density*n**3*diameter**5;
  const thrustN=ct*density*n*n*diameter**4;
  assert.ok(shaftPowerW<electricalPowerW&&thrustN>0);
  return {rpm,shaftTorqueNm,shaftPowerW,electricalPowerW,thrustN,motorEscEfficiency:shaftPowerW/electricalPowerW};
}

function electricalOperatingPoint(atRpm,nodes,targetW){
  const power=nodes.map(r=>atRpm(r.rpm).electricalPowerW);
  assert.ok(power.every((w,i)=>!i||w>power[i-1]));
  assert.ok(targetW>=power[0]&&targetW<=power.at(-1));
  let lo=nodes[0].rpm,hi=nodes.at(-1).rpm;
  for(let i=0;i<44;i++){
    const mid=(lo+hi)/2;
    if(atRpm(mid).electricalPowerW<targetW)lo=mid;
    else hi=mid;
  }
  const result=atRpm((hi+lo)/2);
  assert.ok(Math.abs(result.electricalPowerW-targetW)<1e-8);
  return result;
}

// Apply the same illustrative pack constraints used in the power coverage audit.
function packAtDemand(pack,limits,demandW,avionicsW){
  const {openCircuitV:v,resistanceOhm:r}=pack;
  const maxCurrent=Math.min(limits.currentLimitA,(v-limits.minimumVoltageV)/r,v/(2*r));
  const totalW=Math.min(demandW+avionicsW,maxCurrent*(v-r*maxCurrent));
  const currentA=2*totalW/(v+Math.sqrt(v*v-4*r*totalW));
  const voltageV=v-r*currentA;
  assert.ok(voltageV>=limits.minimumVoltageV-1e-9&&Math.abs(voltageV*currentA-totalW)<1e-9);
  return {terminalPowerW:totalW,voltageV,currentA,motorElectricalPowerW:totalW-avionicsW,
    limited:totalW<demandW+avionicsW};
}

// The override is confined to fixed-state calls in this staged copy.
function stageWakeProbe(runtime){
  const file=path.join(runtime,'trainer-installation.js'),source=readFileSync(file,'utf8');
  const anchor='function propellerFor(model,state,environment,throttle) {';
  assert.equal(source.split(anchor).length,2);
  writeFileSync(file,source.replace(anchor,anchor+'\n  if (environment.wakeAuditPropulsion) return environment.wakeAuditPropulsion;'));
}

function modelWakeInputs(base,input,density,diameter){
  const area=Math.PI*diameter**2/4,axial=base.axialAirspeedMs;
  const inducedVelocityMs=Math.sqrt(axial**2/4+input.thrustN/(2*density*area))-axial/2;
  const diskPowerW=input.thrustN*(axial+inducedVelocityMs);
  assert.ok(diskPowerW>0&&diskPowerW<input.shaftPowerW);
  const inferredShaftTorqueNm=input.shaftPowerW/(2*Math.PI*input.rpm/60);
  assert.ok(Math.abs(inferredShaftTorqueNm-input.shaftTorqueNm)<1e-8);
  return {...base,...input,inducedVelocityMs,diskPowerW};
}

async function replay({runtime,files,archived,caseData,measurements,packs,limits,guidance}){
  const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},{calibratedAirLoads},{propulsionLoads}]=
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion'].map(fly));
  const trainer=createTrainer3D(read(files[0])),bench=createCalibratedGround(trainer,read(files[1]));
  const model=createCalmTakeoff(bench,{
    powerLimitW:350,pitchHandoffMode:'bounded-ramp',pitchRateTaper:true,centerlineGuidance:{...guidance,noseWheel:true},
    lateThrottle:archived.schedule,groundEffectTable:readRepo('simulation/data/trainer-ground-effect-v1.json'),
    installationTable:{...readRepo('simulation/data/trainer-installation-v1.json'),swirlPolar:readRepo('simulation/data/trainer-swirl-polar-v1.json'),
      tailSwirlPolar:readRepo('simulation/data/trainer-tail-swirl-polar-v1.json')},
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',tailSwirl:true,
      swirlTorqueFraction:.54,finSwirlTransport:archived.mode},
  });
  assert.equal(model.controller.rotationSpeedMs,11);
  const maxTimeS=caseData.samples.at(-1).replay.timeS+.021;
  const run=runCalmTakeoff(model,{maxSubstepS:archived.step,maxTimeS});
  const env=model.environment,diameter=model.propulsion.diameterM,density=env.densityKgM3;
  const samples=caseData.samples.map(earlier=>{
    const {replay:expected}=earlier;
    const row=run.trace.find(s=>s.timeS===expected.timeS);
    assert.ok(row);
    const stored=archived.samples.find(s=>s.timeS===expected.timeS);
    assert.deepEqual(row.actuators,stored.controls);
    assert.equal(row.state.positionWorldM[0],stored.distanceM);
    assert.equal(row.state.positionWorldM[1],stored.crossTrackM);
    const base=propulsionLoads(model.propulsion,row.state,env,row.actuators.throttle);
    assert.ok(Math.abs(base.axialAirspeedMs-expected.axialMs)<1e-8);
    assert.ok(Math.abs(base.thrustN-expected.thrustN)<1e-8&&base.shaftPowerW===expected.shaftW);
    const slice=measurements.map(series=>interpolate(series.points,'speedMs',keys,base.axialAirspeedMs));
    const atRpm=rpm=>electricalAtRpm(slice,rpm,density,diameter);
    const tunnelAtReplayRpm=atRpm(base.rpm);
    const sameShaft={...earlier.tunnel.sameShaftPower,shaftPowerW:base.shaftPowerW};
    const sameShaftProp=modelWakeInputs(base,sameShaft,density,diameter);
    const packCases=packs.map(pack=>{
      const electrical=packAtDemand(pack,limits,base.electricalPowerW,model.propulsion.avionicsPowerW);
      const point=electricalOperatingPoint(atRpm,slice,electrical.motorElectricalPowerW);
      return {id:pack.id,electrical,point,installed:wake(modelWakeInputs(base,point,density,diameter))};
    });
    return {timeS:row.timeS,axialMs:base.axialAirspeedMs,
      original:{rpm:base.rpm,thrustN:base.thrustN,shaftPowerW:base.shaftPowerW,shaftTorqueNm:base.shaftTorqueNm,installed:wake()},
      sameShaft:{rpm:sameShaftProp.rpm,thrustN:sameShaftProp.thrustN,shaftTorqueNm:sameShaftProp.shaftTorqueNm,
        electricalPowerW:atRpm(sameShaftProp.rpm).electricalPowerW,installed:wake(sameShaftProp)},
      tunnelAtReplayRpm,packCases};

    function wake(override){
      const air=calibratedAirLoads(bench.air,row.state,override?{...env,wakeAuditPropulsion:override}:env,row.actuators);
      const d=air.installation;
      assert.ok(d&&d.wingSwirl&&d.tailSwirl?.finTransport);
      const fin=d.tailSwirl.verticalTail;
      assert.ok(fin.strips.length&&fin.strips.every(strip=>!strip.outsideTable));
      return {peakAxialGainMs:d.propwashMaxAxialIncreaseMs,wingRollNm:d.wingSwirl.rollNm,
        tailPitchNm:d.tailSwirl.horizontalTail.pitchNm,finYawNm:fin.yawNm,
        peakFinCrossflowMs:Math.max(...fin.strips.map(s=>s.crossflowMs)),propwashPitchNm:d.propwashPitchNm,
        airPlusShaftRollNm:air.momentBodyNm[0]-(override??base).shaftTorqueNm*model.propulsion.spinDirection};
    }
  });
  console.log(JSON.stringify({wake:archived.mode,step:archived.step,lateRollPowerW:caseData.lateRollPowerW,samples:samples.length}));
  return {mode:archived.mode,step:archived.step,lateRollPowerW:caseData.lateRollPowerW,samples};
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const highRpm=readRepo(highRpmPath),centerline=readRepo(centerlinePath),power=readRepo(powerPath);
  for(const [file,digest] of Object.entries({...highRpm.sourceSha256,...power.sourceSha256})){
    assert.equal(fileHash(path.join(repo,file)),digest,'Stale archived source: '+file);
  }
  assert.equal(highRpm.problem4Closed,false);
  const measurements=combineMeasurements(highRpm.digitized);
  const {files}=trainerResearchInputs(directory);
  const runs=await withTrainerRuntime('trainer-installed-power-',patches,async runtime=>{
    stageWakeProbe(runtime);
    return Promise.all(highRpm.runs.map(caseData=>new Promise((resolve,reject)=>{
      const archived=centerline.runs.find(r=>r.pilot==='nose-wheel'&&r.mode===caseData.mode&&r.step===caseData.contactStepS&&
        Math.round(r.schedule.powerFraction*3500)/10===caseData.lateRollPowerW);
      assert.ok(archived);
      const worker=new Worker(new URL(import.meta.url),{workerData:{runtime,files,archived,caseData,measurements,
        packs:power.packs,limits:power.electrical,guidance:centerline.guidance}});
      worker.once('message',resolve);
      worker.once('error',reject);
      worker.once('exit',code=>{if(code!==0)reject(new Error('Installed-power worker exited '+code));});
    })));
  });
  const all=runs.flatMap(run=>run.samples);
  assert.equal(all.length,highRpm.coverage.samples);
  const wakeMetrics=Object.keys(all[0].original.installed);
  const deltas=rows=>Object.fromEntries(wakeMetrics.map(k=>[k,range(rows.map(r=>({delta:r.sameShaft.installed[k]-r.original.installed[k]})),'delta')]));
  const summary={shaftTorqueBeforeNm:range(all.map(r=>r.original),'shaftTorqueNm'),
    shaftTorqueSamePowerNm:range(all.map(r=>r.sameShaft),'shaftTorqueNm'),
    motorInputAtReplayRpmW:range(all.map(r=>r.tunnelAtReplayRpm),'electricalPowerW'),
    motorInputAtReplayShaftPowerW:range(all.map(r=>r.sameShaft),'electricalPowerW'),
    sameShaftWakeDeltas:Object.fromEntries(['advancing','static'].map(mode=>[mode,deltas(runs.filter(r=>r.mode===mode).flatMap(r=>r.samples))])),
    packCases:power.packs.map(({id})=>{
      const selected=all.map(r=>r.packCases.find(v=>v.id===id));
      return {id,...Object.fromEntries(['voltageV','currentA','motorElectricalPowerW'].map(k=>[k,range(selected.map(v=>v.electrical),k)])),
        ...Object.fromEntries(['rpm','thrustN','shaftPowerW','motorEscEfficiency'].map(k=>[k,range(selected.map(v=>v.point),k)]))};
    }),
  };
  const sources=[...Object.keys(highRpm.sourceSha256),...Object.keys(power.sourceSha256),highRpmPath,powerPath,scriptPath,
    'simulation/runtime/trainer-installation.js','simulation/runtime/trainer-propwash-profile.js',
    'simulation/runtime/trainer-propwash-swirl.js','simulation/runtime/trainer-wake-redirection.js'];
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,powerLimitW:350,
    scope:'Fixed archived full-power ground-roll states. Isolated propeller loads and measured lab motor/ESC electrical coefficients rescaled to trainer air density. Pack parameters are illustrative. No trajectory recalculation from modified loads.',
    sources:{tunnel:{...highRpm.articles.tunnel,electrical:'Figure 11 and equation (23), DC voltage times measured current'},
      installedWingBenchmark:'https://www.eucass.eu/doi/EUCASS2019-0147.pdf',
      manufacturerBatteryBench:{url:'https://www.precisionaerobatics.com/pdf/Thrust%2030%20Data%20Sheet.pdf',rpm:8040,loadedVoltageV:11.19,currentA:34.8,
        staticThrustN:1.82347*9.80665,motor:'PA Thrust 30',esc:'PA Quantum 45',battery:'PA 2200 mAh V2 3S'},
      tytoStatic:{url:'https://database.tytorobotics.com/tests/4439/apc-12x6e-tm-4014-dmr-3040',rpm:6549,electricalW:206.41,shaftW:164.28}},
    measurements,summary,runs,sourceSha256:Object.fromEntries(sources.map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify(summary,null,2));
}
if(isMainThread)await main();
else parentPort.postMessage(await replay(workerData));
