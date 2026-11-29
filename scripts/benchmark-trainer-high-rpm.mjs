import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath='docs/trainer-350w-centerline-verification.json';
const outputPath='docs/trainer-350w-high-rpm-propeller.json';
const scriptPath='scripts/benchmark-trainer-high-rpm.mjs';
const articles={
  tunnel:{url:'https://doi.org/10.3390/s22010002',location:'Table 2 and Figures 9b–d and 10b–d',
    pdfSha256:'4c41441ce6875317f26ce4824844f4828e0085ab3d5392be9c83e539c907ba4b'},
  apc:{url:'https://www.apcprop.com/files/PER3_12x6E.dat',version:'v2022-0915, simulation date 2022-09-22',
    method:'Manufacturer vortex-model predictions for LP12060E'},
};
const density=1.225,diameter=.3048,radiansPerDegree=Math.PI/180;

// Light-green 6-inch-pitch markers read from rendered Figures 9 and 10.
// Rows are [m/s, J from thrust plot, CT, J from torque plot, CQ].
const tunnelMarkers=[
  {pwm:60,points:[
    [5,.140321,.080634,.140451,.005967],
    [10,.281640,.064802,.281749,.005606],
    [15,.408540,.041249,.408965,.004715],
  ]},
  {pwm:80,points:[
    [5,.112376,.087562,.112892,.005889],
    [10,.226200,.078996,.227299,.006138],
    [15,.336773,.064426,.336920,.005889],
  ]},
  {pwm:90,points:[
    [5,.104175,.090668,.104896,.006027],
    [10,.210541,.082255,.211574,.006148],
    [15,.315443,.070217,.316072,.006173],
  ]},
];

// Near the replay's full-power roll band only. Rows are [mph, CT, CP]
// transcribed from the 8,000 and 9,000 RPM blocks of the APC file.
const apcRows=[
  {rpm:8000,points:[[12.10,.0824,.0330],[14.11,.0801,.0330],[16.13,.0776,.0329]]},
  {rpm:9000,points:[[11.35,.0850,.0328],[13.62,.0828,.0329],[15.89,.0805,.0330]]},
];

function interpolate(rows,key,fields,value){
  const i=rows.findIndex(r=>r[key]>=value);
  if(i<0||value<rows[0][key])return null;
  const upper=rows[i];
  if(upper[key]===value)return upper;
  const lower=rows[i-1],fraction=(value-lower[key])/(upper[key]-lower[key]);
  return Object.fromEntries(fields.map(k=>[k,lower[k]+(upper[k]-lower[k])*fraction]));
}

function loads(rpm,ct,cp){
  const n=rpm/60;
  const thrustN=ct*density*n**2*diameter**4;
  const shaftW=cp*density*n**3*diameter**5;
  return {rpm,ct,cp,thrustN,shaftW,shaftTorqueNm:shaftW/(2*Math.PI*n)};
}

const digitized=tunnelMarkers.map(({pwm,points})=>({pwm,points:points.map(([speedMs,jT,ct,jQ,cq])=>{
  const rpm=60*speedMs/(diameter*(jT+jQ)/2);
  assert.ok(Math.abs(jT-jQ)<.002);
  return {speedMs,jT,jQ,cq,...loads(rpm,ct,2*Math.PI*cq)};
})}));
const apc=apcRows.map(({rpm,points})=>({rpm,points:points.map(([mph,ct,cp])=>({rpm,speedMs:mph*.44704,ct,cp}))}));

function atSpeed(map,speedMs){
  const rows=map.map(series=>interpolate(series.points,'speedMs',['rpm','ct','cp'],speedMs));
  return rows.some(row=>!row)?null:rows;
}

function atRpm(rows,rpm){
  const coeff=interpolate(rows,'rpm',['ct','cp'],rpm);
  return coeff?loads(rpm,coeff.ct,coeff.cp):null;
}

function atShaftPower(rows,shaftW){
  let lo=rows[0].rpm,hi=rows.at(-1).rpm;
  const curve=rows.map(r=>loads(r.rpm,r.ct,r.cp).shaftW);
  assert.ok(curve.every((w,i)=>!i||w>curve[i-1]));
  if(shaftW<curve[0]||shaftW>curve.at(-1))return null;
  for(let i=0;i<42;i++){
    const mid=(lo+hi)/2;
    if(atRpm(rows,mid).shaftW<shaftW)lo=mid;
    else hi=mid;
  }
  const result=atRpm(rows,(lo+hi)/2);
  assert.ok(Math.abs(result.shaftW-shaftW)<1e-8);
  return result;
}

const extent=(rows,key)=>[Math.min(...rows.map(r=>r[key])),Math.max(...rows.map(r=>r[key]))];

function reconstructLoads(s,propulsion,trainer,quaternionFromEuler,propulsionLoads){
  const forwardMs=Math.sqrt(Math.max(0,s.speedMs**2-s.lateralSpeedMs**2-s.climbRateMs**2));
  const orientationBodyToWorld=quaternionFromEuler(...[s.bankDeg,s.pitchDeg,s.headingDeg].map(v=>v*radiansPerDegree));
  // The roll rate does not contribute to axial velocity at the propeller hub.
  const angularVelocityBodyRadS=[0,s.pitchRateDegS*radiansPerDegree,(s.rHat??0)*2*s.speedMs/trainer.data.model.spanM];
  const state={timeS:s.timeS,positionWorldM:[s.distanceM,s.crossTrackM,-s.cgHeightM],orientationBodyToWorld,angularVelocityBodyRadS,
    velocityWorldMs:[forwardMs,s.lateralSpeedMs,-s.climbRateMs]};
  const p=propulsionLoads(propulsion,state,{densityKgM3:density,windWorldMs:[0,0,0]},s.controls.throttle);
  assert.ok(Math.abs(p.electricalPowerW-s.motorPowerW)<1e-9);
  return {timeS:s.timeS,axialMs:p.axialAirspeedMs,rpm:p.rpm,thrustN:p.thrustN,shaftW:p.shaftPowerW,electricalW:p.electricalPowerW};
}

async function main(){
  const [directory,output=path.join(repo,outputPath)]=process.argv.slice(2);
  if(!directory)throw new Error('Provide the archived trainer span-search directory.');
  const reference=read(path.join(repo,referencePath));
  assert.equal(reference.rotationTriggerMs,11);
  for(const [file,digest] of Object.entries(reference.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  const {files}=trainerResearchInputs(directory);
  const traces=reference.runs.filter(r=>r.pilot==='nose-wheel');
  assert.equal(traces.length,8);
  const runs=await withTrainerRuntime('trainer-high-rpm-',basePatches,async runtime=>{
    const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
    const [{createTrainer3D},{createTrainerPropulsion,propulsionLoads},{quaternionFromEuler}]=await Promise.all(
      ['trainer-3d','trainer-propulsion','rigid-body'].map(fly));
    const trainer=createTrainer3D(read(files[0]));
    const propulsion=createTrainerPropulsion(trainer,{powerLimitW:350});
    assert.equal(propulsion.diameterM,diameter);
    const nominal=s=>reconstructLoads(s,propulsion,trainer,quaternionFromEuler,propulsionLoads);
    const between=(map,row)=>{
      const speedSlice=atSpeed(map,row.axialMs);
      if(!speedSlice)return {sameRpm:null,sameShaftPower:null};
      return {sameRpm:atRpm(speedSlice,row.rpm),sameShaftPower:atShaftPower(speedSlice,row.shaftW)};
    };
    return traces.map(run=>{
      const samples=run.samples.filter(s=>s.motorPowerW===350&&s.commandPhase==='accelerate').map(s=>{
        const replay=nominal(s);
        const tunnel=between(digitized,replay),apcModel=between(apc,replay);
        assert.ok(tunnel.sameRpm&&tunnel.sameShaftPower&&apcModel.sameRpm&&apcModel.sameShaftPower);
        return {replay,tunnel,apcModel};
      });
      const sampleNear=target=>run.samples.reduce((a,b)=>
        Math.abs(a.speedMs-target)<=Math.abs(b.speedMs-target)?a:b);
      const later=[nominal(sampleNear(10)),nominal(run.rotationSample),nominal(sampleNear(15))];
      assert.ok(samples.length>0&&later.every(row=>row.rpm<8000));
      return {mode:run.mode,contactStepS:run.step,lateRollPowerW:Math.round(run.schedule.powerFraction*3500)/10,samples,later};
    });
  });
  const fullPower=runs.flatMap(r=>r.samples);
  function summary(rows){
    return Object.fromEntries(['axialMs','rpm','thrustN','shaftW','shaftTorqueNm']
      .filter(key=>Number.isFinite(rows[0][key])).map(key=>[key,extent(rows,key)]));
  }
  const coverage={samples:fullPower.length,replay:summary(fullPower.map(s=>s.replay)),
    tunnelSameRpm:summary(fullPower.map(s=>s.tunnel.sameRpm)),tunnelSameShaftPower:summary(fullPower.map(s=>s.tunnel.sameShaftPower)),
    apcSameRpm:summary(fullPower.map(s=>s.apcModel.sameRpm)),apcSameShaftPower:summary(fullPower.map(s=>s.apcModel.sameShaftPower))};
  const report={schemaVersion:1,problem4Closed:false,trainerValidated:false,rotationTriggerMs:11,powerLimitW:350,
    scope:'Isolated-propeller graph estimates and published APC predictions evaluated at archived high-power ground-roll samples. No forces fed back into the replays.',
    densityKgM3:density,diameterM:diameter,articles,digitized,apcRows,coverage,runs,
    sourceSha256:Object.fromEntries([...Object.keys(reference.sourceSha256),referencePath,scriptPath].map(file=>[file,fileHash(path.join(repo,file))]))};
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify({coverage,tunnel80:digitized.find(r=>r.pwm===80).points,
    later:[0,1,2].map(i=>summary(runs.map(r=>r.later[i])))},null,2));
}
await main();
