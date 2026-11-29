import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {fileHash,read,repo,trainerResearchInputs} from './stage-trainer-research.mjs';
import {bodyToWorld,quaternionFromEuler,worldToBody} from '../simulation/runtime/rigid-body.js';
import {createTrainerWheelContacts} from '../simulation/runtime/wheel-contact.js';
import {axialWakeAt} from '../simulation/runtime/trainer-installation.js';
import {createWakeRedirectionSampler} from '../simulation/runtime/trainer-wake-redirection.js';
import {LOW_ADVANCE_WAKE,wakeProfileAt} from '../simulation/runtime/trainer-propwash-profile.js';
import {createWingWakeProfile} from '../simulation/trainer-wing-wake-profile.mjs';

const wingPath='docs/trainer-350w-wing-wake-profile.json';
const strengthPath='docs/trainer-propwash-strength-benchmark.json';
const tablePath='simulation/data/trainer-installation-v1.json';
const srcFile='scripts/benchmark-trainer-inner-wing-wake.mjs';
const readRepo=file=>read(path.join(repo,file));
const density=1.225,diameter=.3048,radius=diameter/2;
const itaUrl='https://doi.org/10.1007/s40430-026-06840-6';
const delftUrl='https://doi.org/10.1007/s12650-017-0439-1';
const curveAtWing=createWingWakeProfile(LOW_ADVANCE_WAKE.observed);
const limits=values=>[Math.min(...values),Math.max(...values)];
const lerp=(a,b,f)=>a+f*(b-a);

// Open-section thrust-coefficient traces from ITA Figures 9–11.
// Each pair is advance ratio and the median of local green plot pixels.
const ita=[
  {rpm:5500,points:[[0.275,0.0719],[0.3,0.0675],[0.325,0.0632],[0.35,0.0586],[0.375,0.0534],[0.4,0.0485],[0.425,0.0439],[0.45,0.0393]]},
  {rpm:6000,points:[[0.275,0.0753],[0.3,0.0695],[0.325,0.0655],[0.35,0.0604],[0.375,0.057],[0.4,0.0548],[0.425,0.052],[0.45,0.0467]]},
  {rpm:7000,points:[[0.275,0.0774],[0.3,0.0741],[0.325,0.07],[0.35,0.066],[0.375,0.0616],[0.4,0.0571],[0.425,0.0519],[0.45,0.0469]]},
];
const itaDigitizationAllowanceCt=.001;
const itaReportedMaximumCt=.0035;
const itaFigureSha256=[
  '9b45b1c1dcae3a742ef7d8c5bcc2ed8d171e354931217276ea7d2cadcd78f13',
  'fca6b104cacacd334cad9b67dd37de3bc02022b7cd7c38e7f7cdaac850cecb68',
  '70aa190f63af50152e3635be8dbd9ca538771941559282e809f8a58ec4c9b047',
];
// Deters et al. compare a load-cell reading and a pressure-derived wake
// integral for the same NR640 run. These fractions describe measured recovery
// of the estimate, not loss of the propeller's actual force.
const recovery={propeller:'5 inch NR640',rpm:6000,freestreamMs:20*.3048,loadCellOz:.38,
  observations:[[.125,.38],[.5,.33],[1,.33],[2,.30],[3,.30]]};
const fractions=[.30/recovery.loadCellOz,.33/recovery.loadCellOz,1];

function interpolate(points,x){
  if(points.length<2||x<points[0][0]||x>points.at(-1)[0])return null;
  const i=points.findIndex(p=>p[0]>=x);
  if(points[i][0]===x)return points[i][1];
  const [a,v0]=points[i-1],[b,v1]=points[i];
  return lerp(v0,v1,(x-a)/(b-a));
}

function coefficient(curves,axialMs,rpm){
  const upper=curves.findIndex(curve=>curve.rpm>=rpm);
  if(upper<0||rpm<curves[0].rpm)return null;
  const at=curve=>interpolate(curve.points,axialMs/(curve.rpm/60*diameter));
  const high=curves[upper],highCt=at(high);
  if(high.rpm===rpm)return highCt;
  const low=curves[upper-1],lowCt=at(low);
  if(lowCt===null||highCt===null)return null;
  return lerp(lowCt,highCt,(rpm-low.rpm)/(high.rpm-low.rpm));
}

function loadUiuc(published,directory){
  return published.uiuc.sources.filter(c=>c.rpm>=5000).map(({url,rpm,sha256})=>{
    const file=path.join(directory,path.basename(url));
    assert.equal(fileHash(file),sha256);
    const [header,...lines]=readFileSync(file,'utf8').trim().split(/\r?\n/);
    assert.match(header,/^J\s+CT\s+CP\s+eta/);
    const points=[...new Map(lines.map(line=>line.trim().split(/\s+/).slice(0,2).map(Number)))].sort((a,b)=>a[0]-b[0]);
    assert.ok(points.every(([j,ct])=>Number.isFinite(j)&&Number.isFinite(ct)));
    return {rpm,points,url,sha256};
  }).sort((a,b)=>a.rpm-b.rpm);
}

function reconstructPose(snapshot){
  const wheels=createTrainerWheelContacts().wheels;
  const gap=id=>snapshot.wheels.find(w=>w.id===id).gapM;
  const [left,right,nose]=wheels;
  const pitch=snapshot.pitchDeg*Math.PI/180;
  const bank=Math.asin((gap(left.id)-gap(right.id))/((right.offsetBodyM[1]-left.offsetBodyM[1])*Math.cos(pitch)));
  const orientationBodyToWorld=quaternionFromEuler(bank,pitch,0);
  const down=vector=>bodyToWorld(orientationBodyToWorld,vector)[2];
  const height=gap(left.id)+down(left.offsetBodyM);
  assert.ok(Math.abs(height-down(nose.offsetBodyM)-gap(nose.id))<1e-8);
  return {positionWorldM:[snapshot.distanceM,0,-height],orientationBodyToWorld};
}

function evaluateWing({state,table,propulsion,axialMs,rpm,thrustN,fraction,wall}){
  const induced=Math.sqrt(axialMs**2/4+thrustN/(2*density*Math.PI*radius**2))-axialMs/2;
  // Fixed, straight velocity reconstruction. A small pitch and roll are kept
  // when projecting the mirrored runway sample and the disk drift.
  const atDisk=worldToBody(state.orientationBodyToWorld,[axialMs,0,0]);
  const prop={axialAirspeedMs:axialMs,rpm};
  const sampleAxial=(point,shift=0)=>{
    const distanceM=propulsion.offsetBodyM[0]-point[0];
    const wake=axialWakeAt(distanceM,radius,axialMs,induced);
    const travel=distanceM/(axialMs+wake.speedIncreaseMs);
    const r=Math.hypot(point[1]-propulsion.offsetBodyM[1]+atDisk[1]*travel-shift,
      point[2]-propulsion.offsetBodyM[2]+atDisk[2]*travel);
    const params={distanceM,propellerRadiusM:radius,axialMs,rpm,wake};
    const excess=curveAtWing({...params,prior:wakeProfileAt(params)})(r);
    const flux=fraction*excess*(axialMs+excess);
    const increaseMs=2*flux/(axialMs+Math.sqrt(axialMs**2+4*flux));
    return {increaseMs,nominalIncreaseMs:wake.speedIncreaseMs};
  };
  const sample=createWakeRedirectionSampler({mode:wall?'both':'wing',state,table,propulsion,prop,sampleAxial});
  const stations=table.surfaces.wing.stations.map(station=>{
    const {velocity,reflectedIncreaseMs}=sample(station.pointM);
    return {spanM:station.pointM[1],areaM2:station.areaM2,excessMs:velocity[0],reflectedIncreaseMs};
  });
  const inner=stations.filter(s=>Math.abs(s.spanM)<=radius);
  const sum=(rows,fn)=>rows.reduce((total,row)=>total+fn(row),0);
  const innerAreaM2=sum(inner,s=>s.areaM2);
  const meanExcessMs=sum(inner,s=>s.areaM2*s.excessMs)/innerAreaM2;
  return {thrustN,fraction,wall,meanExcessMs,maxExcessMs:Math.max(...inner.map(s=>s.excessMs)),
    meanSpeedMs:axialMs+meanExcessMs,peakSpeedMs:axialMs+Math.max(...inner.map(s=>s.excessMs)),
    maxMirrorMs:Math.max(...inner.map(s=>s.reflectedIncreaseMs)),innerAreaM2,
    wingAxialAreaMsM2:sum(stations,s=>s.areaM2*s.excessMs),
    wholeWingPeakMs:Math.max(...stations.map(s=>s.excessMs)),innerStations:inner};
}

const [directory,uiucDirectory,output=path.join(repo,'docs/trainer-inner-wing-wake-bounds.json')]=process.argv.slice(2);
if(!uiucDirectory)throw new Error('Provide the trainer span-search and UIUC propeller data directories.');
const reference=readRepo(wingPath),published=readRepo(strengthPath),table=readRepo(tablePath);
assert.equal(reference.rotationTriggerMs,11);
assert.equal(reference.clearanceDistanceToleranceM,.05);
assert.equal(reference.problem4Closed,false);
for(const [file,digest] of Object.entries(reference.sourceSha256))assert.equal(fileHash(path.join(repo,file)),digest,file);
const {files}=trainerResearchInputs(directory);
const mass=read(files[0]).model.massProperties;
const hub=mass.components.find(c=>c.name==='Motor and propeller').cgBodyM;
const propulsion={diameterM:diameter,spinDirection:1,offsetBodyM:hub.map((v,i)=>v-mass.cgBodyM[i])};
const uiuc=loadUiuc(published,uiucDirectory);
assert.ok(uiuc.length>=3);
const cases=reference.runs.flatMap(run=>run.matched.filter(s=>[10.75,10.9].includes(s.speed)).map(({speed,sample})=>{
  assert.ok(sample);
  const state=reconstructPose(sample);
  const axialMs=worldToBody(state.orientationBodyToWorld,[speed,0,0])[0];
  const rpm=60*axialMs/(diameter*sample.advanceRatio);
  const scale=density*(rpm/60)**2*diameter**4;
  const itaCt=coefficient(ita,axialMs,rpm),uiucCt=coefficient(uiuc,axialMs,rpm);
  assert.ok(itaCt>0);
  const ctWidth=itaDigitizationAllowanceCt+itaReportedMaximumCt;
  const thrusts=limits([scale*(itaCt-ctWidth),scale*(itaCt+ctWidth),...(uiucCt===null?[]:[scale*uiucCt])]);
  const common={state,table,propulsion,axialMs,rpm};
  const replayReference=evaluateWing({...common,thrustN:sample.thrustN,fraction:1,wall:true});
  const referenceErrors={peakMs:Math.abs(replayReference.wholeWingPeakMs-sample.wingPeakMs),
    areaFraction:Math.abs(replayReference.wingAxialAreaMsM2/sample.wingAxialAreaMsM2-1)};
  assert.ok(referenceErrors.peakMs<.10&&referenceErrors.areaFraction<.02);
  const evaluate=(thrustN,fraction,wall)=>evaluateWing({...common,thrustN,fraction,wall});
  const scenarios=thrusts.flatMap(t=>fractions.flatMap(f=>[false,true].map(wall=>evaluate(t,f,wall))));
  const groundEffectMs=Math.max(...scenarios.filter(s=>s.wall).map(s=>s.meanExcessMs-
    scenarios.find(a=>!a.wall&&a.thrustN===s.thrustN&&a.fraction===s.fraction).meanExcessMs));
  return {mode:run.mode,step:run.step,schedule:run.schedule,speed,axialMs,rpm,advanceRatio:sample.advanceRatio,
    hubHeightOverDiameter:(-state.positionWorldM[2]-bodyToWorld(state.orientationBodyToWorld,propulsion.offsetBodyM)[2])/diameter,
    thrustCurve:{itaCt,uiucCt,itaThrustN:itaCt*scale,uiucThrustN:uiucCt===null?null:uiucCt*scale,thrusts},
    referenceErrors,replayReference,scenarios,groundEffectMs,
    meanExcessBoundsMs:limits(scenarios.map(s=>s.meanExcessMs)),peakExcessBoundsMs:limits(scenarios.map(s=>s.maxExcessMs))};
}));
assert.equal(cases.length,16);
const sourceFiles=[...Object.keys(reference.sourceSha256),wingPath,strengthPath,srcFile];
const report={schemaVersion:1,rotationTriggerMs:11,clearanceDistanceToleranceM:.05,problem4Closed:false,trainerValidated:false,
  scope:'Conditional fixed-state transfer. The thrust and wake references use different test installations. An ideal image runway is evaluated independently of the measured axial-momentum recovery sensitivity.',
  sources:{ita:{url:itaUrl,figures:[9,10,11],curves:ita,itaDigitizationAllowanceCt,itaReportedMaximumCt,figureSha256:itaFigureSha256},
    uiuc:{runs:uiuc.map(({rpm,url,sha256})=>({rpm,url,sha256}))},poweredWing:reference.sourceUrl,
    pairedWake:{url:published.wake.paired.source,tables:[1,3],recovery,localProbeComparison:published.wake.paired},ground:delftUrl},
  momentumFractions:fractions,definition:'Inner wing means the weighted strip stations within one propeller radius of the fuselage centerline on either side.',
  cases,sourceSha256:Object.fromEntries(sourceFiles.map(file=>[file,fileHash(path.join(repo,file))]))};
writeFileSync(output,JSON.stringify(report,null,2)+'\n');
for(const c of cases.filter(c=>c.step===.0005))console.log(JSON.stringify({mode:c.mode,speed:c.speed,rpm:c.rpm,
  powerW:c.schedule.powerFraction*350,thrustN:c.thrustCurve,mean:c.meanExcessBoundsMs,peak:c.peakExcessBoundsMs,
  meanReference:c.replayReference.meanExcessMs,groundEffectMs:c.groundEffectMs,replayError:c.referenceErrors}));
