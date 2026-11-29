import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath='docs/trainer-350w-centerline-verification.json';
const propellerSource='docs/trainer-propwash-strength-benchmark.json';
const reportPath='docs/trainer-350w-power-coverage.json';
const readRepo=file=>read(path.join(repo,file));
const rad=Math.PI/180;
const packs=[
  {id:'lower-resistance',openCircuitV:16.8,resistanceOhm:.04},
  {id:'more-sag',openCircuitV:15.2,resistanceOhm:.08},
];
const electrical={minimumVoltageV:13.2,currentLimitA:40,escEfficiency:.96,motorEfficiency:.85};

function packLoads(pack,motorDemandW,avionicsW){
  const {openCircuitV:v,resistanceOhm:r}=pack;
  const {minimumVoltageV,currentLimitA,escEfficiency,motorEfficiency}=electrical;
  const maxCurrent=Math.min(currentLimitA,(v-minimumVoltageV)/r,v/(2*r));
  const maxWatts=(v-r*maxCurrent)*maxCurrent;
  const requestedW=motorDemandW+avionicsW;
  const terminalW=Math.min(requestedW,maxWatts);
  // Stable root of P = I (Voc - I R), on the branch below maximum-power current.
  const currentA=2*terminalW/(v+Math.sqrt(v*v-4*r*terminalW));
  const voltageV=v-r*currentA;
  const batteryLossW=r*currentA*currentA;
  const shaftW=(terminalW-avionicsW)*escEfficiency*motorEfficiency;
  return {requestedW,terminalW,voltageV,currentA,batteryLossW,shaftW,limited:terminalW<requestedW};
}

function readCoefficientMap(directory,rows){
  return rows.map(({rpm,url,sha256})=>{
    const file=path.join(directory,path.basename(url)),raw=fileHash(file);
    assert.equal(raw,sha256,'Unexpected propeller input: '+file);
    const [header,...lines]=readFileSync(file,'utf8').trim().split(/\r?\n/);
    assert.deepEqual(header.trim().split(/\s+/),['J','CT','CP','eta']);
    const values=new Map();
    for(const line of lines){
      const [advance,ct,cp]=line.trim().split(/\s+/).map(Number);
      assert.ok([advance,ct,cp].every(Number.isFinite)&&advance>0&&cp>0);
      const point={advance,ct,cp};
      if(values.has(advance))assert.deepEqual(values.get(advance),point);
      values.set(advance,point);
    }
    return {rpm,points:[...values.values()].sort((a,b)=>a.advance-b.advance)};
  }).sort((a,b)=>a.rpm-b.rpm);
}

function blend(a,b,t){
  return {ct:a.ct+t*(b.ct-a.ct),cp:a.cp+t*(b.cp-a.cp)};
}

function atAdvance(points,advance){
  const i=points.findIndex(p=>p.advance>=advance);
  if(i<0||advance<points[0].advance)return null;
  if(points[i].advance===advance)return points[i];
  const a=points[i-1],b=points[i];
  return blend(a,b,(advance-a.advance)/(b.advance-a.advance));
}

function atRpm(map,rpm,advance){
  const i=map.findIndex(run=>run.rpm>=rpm);
  if(i<0||rpm<map[0].rpm)return {outside:'rpm'};
  const hi=map[i];
  const b=atAdvance(hi.points,advance);
  if(hi.rpm===rpm)return b?{coefficients:b}:{outside:'advance-ratio'};
  const lo=map[i-1],a=atAdvance(lo.points,advance);
  return a&&b?{coefficients:blend(a,b,(rpm-lo.rpm)/(hi.rpm-lo.rpm))}:{outside:'advance-ratio'};
}

// Hold axial speed and shaft power fixed. Search only where both measured
// RPM runs bracket advance ratio. The endpoints are included independently
// of whether the realized trainer RPM would lie in the tunnel's domain.
function matchShaftPower(map,axialMs,shaftW,density,diameter){
  if(axialMs<=0||shaftW<=0)return [];
  const matches=[];
  for(let i=1;i<map.length;i++){
    const a=map[i-1],b=map[i],scale=60*axialMs/diameter;
    const minAdvance=Math.max(a.points[0].advance,b.points[0].advance);
    const maxAdvance=Math.min(a.points.at(-1).advance,b.points.at(-1).advance);
    if(minAdvance>maxAdvance)continue;
    const low=Math.max(a.rpm,scale/maxAdvance),high=Math.min(b.rpm,scale/minAdvance);
    if(low>high)continue;
    const at=rpm=>{
      const advance=Math.max(minAdvance,Math.min(maxAdvance,scale/rpm));
      const n=rpm/60,{ct,cp}=blend(atAdvance(a.points,advance),atAdvance(b.points,advance),(rpm-a.rpm)/(b.rpm-a.rpm));
      return {rpm,advance,thrustN:ct*density*n*n*diameter**4,shaftW:cp*density*n**3*diameter**5};
    };
    let lo=low,hi=high;
    const aPower=at(low).shaftW,bPower=at(high).shaftW;
    if(shaftW<aPower||shaftW>bPower)continue;
    for(let j=0;j<42;j++){
      const mid=(lo+hi)/2;
      if(at(mid).shaftW<shaftW)lo=mid;
      else hi=mid;
    }
    const root=at((lo+hi)/2);
    assert.ok(Math.abs(root.shaftW-shaftW)<1e-8);
    if(!matches.some(row=>Math.abs(row.rpm-root.rpm)<1e-7))matches.push(root);
  }
  return matches;
}

function auditSamples(run,propulsion,map,fly){
  const {quaternionFromEuler,propulsionLoads}=fly;
  const rho=1.225,D=propulsion.diameterM;
  const rows=run.samples.map(s=>{
    const vx=Math.sqrt(Math.max(0,s.speedMs*s.speedMs-s.lateralSpeedMs*s.lateralSpeedMs-s.climbRateMs*s.climbRateMs));
    const orientation=quaternionFromEuler(s.bankDeg*rad,s.pitchDeg*rad,s.headingDeg*rad);
    const velocityWorldMs=[vx,s.lateralSpeedMs,-s.climbRateMs];
    // Roll rate has no contribution to the propeller-axis inflow term.
    const angularVelocityBodyRadS=[0,s.pitchRateDegS*rad,(s.rHat??0)*2*s.speedMs/2.15];
    const nominal=propulsionLoads(propulsion,{timeS:s.timeS,positionWorldM:[s.distanceM,s.crossTrackM,-s.cgHeightM],orientationBodyToWorld:orientation,velocityWorldMs,angularVelocityBodyRadS},
      {densityKgM3:rho,windWorldMs:[0,0,0]},s.controls.throttle);
    assert.ok(Math.abs(nominal.electricalPowerW-s.motorPowerW)<1e-9);
    const n=nominal.rpm/60,advance=n===0?null:nominal.axialAirspeedMs/(n*D);
    const lookup=atRpm(map,nominal.rpm,advance);
    const data=lookup.coefficients?{thrustN:lookup.coefficients.ct*rho*n*n*D**4,shaftW:lookup.coefficients.cp*rho*n**3*D**5}:null;
    const load=packs.map(pack=>packLoads(pack,nominal.electricalPowerW,propulsion.avionicsPowerW));
    return {timeS:s.timeS,phase:s.commandPhase,airspeedMs:s.speedMs,axialMs:nominal.axialAirspeedMs,rpm:nominal.rpm,advance,
      nominal:{thrustN:nominal.thrustN,shaftW:nominal.shaftPowerW,electricalW:nominal.electricalPowerW},
      tunnel:data,outside:lookup.outside??null,packs:load};
  });
  const supported=rows.filter(row=>row.tunnel);
  const packSummary=packs.map((pack,i)=>{
    const data=rows.map(r=>r.packs[i]);
    return {id:pack.id,lowestVoltageV:Math.min(...data.map(r=>r.voltageV)),peakCurrentA:Math.max(...data.map(r=>r.currentA)),
      peakShaftW:Math.max(...data.map(r=>r.shaftW)),limitedSamples:data.filter(r=>r.limited).length};
  });
  const rotation=rows.find(r=>r.timeS===run.rotation.timeS);
  assert.ok(rotation);
  const atEqualShaftPower=matchShaftPower(map,rotation.axialMs,rotation.nominal.shaftW,rho,D);
  return {mode:run.mode,lateRollPowerW:run.schedule.powerFraction*350,samples:rows.length,asRunRotation:rotation,
    atEqualShaftPower,
    supported:supported.length,highestRpm:Math.max(...rows.map(r=>r.rpm)),
    outsideRpm:rows.filter(r=>r.outside==='rpm').length,outsideAdvance:rows.filter(r=>r.outside==='advance-ratio').length,
    peakPowerSample:rows.reduce((a,b)=>a.nominal.electricalW>=b.nominal.electricalW?a:b),packSummary};
}

async function main(){
  const [trainers,directory,output=path.join(repo,reportPath)]=process.argv.slice(2);
  if(!trainers||!directory)throw new Error('Provide the archived trainer span-search and six UIUC data files.');
  const {files}=trainerResearchInputs(trainers);
  const reference=readRepo(referencePath);
  for(const [file,digest] of Object.entries(reference.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
  const sources=readRepo(propellerSource).uiuc.sources;
  const map=readCoefficientMap(directory,sources);
  const traces=reference.runs.filter(r=>r.pilot==='nose-wheel'&&r.step===.0005);
  assert.equal(traces.length,4);
  const report=await withTrainerRuntime('trainer-power-coverage-',basePatches,async runtime=>{
    const fly=name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
    const [{createTrainer3D},{createTrainerPropulsion,propulsionLoads},{quaternionFromEuler}]=await Promise.all(
      ['trainer-3d','trainer-propulsion','rigid-body'].map(fly));
    const propulsion=createTrainerPropulsion(createTrainer3D(read(files[0])),{powerLimitW:350});
    for(const pack of packs){
      const row=packLoads(pack,350,propulsion.avionicsPowerW);
      assert.ok(row.voltageV>=electrical.minimumVoltageV-1e-10&&row.currentA<=electrical.currentLimitA);
      assert.ok(Math.abs(row.voltageV*row.currentA-row.terminalW)<1e-10&&row.shaftW<row.terminalW);
    }
    assert.equal(packLoads(packs[0],350,propulsion.avionicsPowerW).limited,false);
    assert.equal(packLoads(packs[1],350,propulsion.avionicsPowerW).limited,true);
    for(const run of map){
      const p=run.points[0];
      assert.equal(atRpm(map,run.rpm,p.advance).coefficients,p);
      assert.equal(atRpm(map,run.rpm,0).outside,'advance-ratio');
    }
    const runs=traces.map(trace=>auditSamples(trace,propulsion,map,{quaternionFromEuler,propulsionLoads}));
    return {schemaVersion:1,trainerValidated:false,problem4Closed:false,rotationTriggerMs:11,
      scope:'Published APC 12 x 6 coefficients at matched assumed RPM and advance ratio through initial climb, plus matched shaft power and airspeed at rotation. Hypothetical pack sag and constant ESC and motor efficiencies are evaluated on the same recorded demands.',
      limits:{minRpm:map[0].rpm,maxRpm:map.at(-1).rpm,noExtrapolation:true},electrical,packs,runs,sources,
      sourceSha256:Object.fromEntries([...Object.keys(reference.sourceSha256),referencePath,propellerSource,'scripts/benchmark-trainer-power-coverage.mjs']
        .map(file=>[file,fileHash(path.join(repo,file))]))};
  });
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  console.log(JSON.stringify(report.runs.map(r=>({wake:r.mode,power:r.lateRollPowerW,supported:r.supported,samples:r.samples,
    highestRpm:r.highestRpm,rotation:r.asRunRotation,atEqualShaftPower:r.atEqualShaftPower,packSummary:r.packSummary}))));
}
await main();
