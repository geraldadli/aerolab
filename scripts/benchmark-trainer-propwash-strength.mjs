import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';
import {axialWakeAt} from '../simulation/runtime/trainer-installation.js';
import {LOW_ADVANCE_WAKE,wakeProfileAt} from '../simulation/runtime/trainer-propwash-profile.js';

const [dataDirectory,searchDirectory,output=path.join(repo,'docs/trainer-propwash-strength-benchmark.json')] = process.argv.slice(2);
if (!dataDirectory || !searchDirectory) throw new Error('Provide the UIUC data and archived trainer span-search directories.');

const densityKgM3 = 1.225, diameterM = .3048;
const uiucUrl = 'https://m-selig.ae.illinois.edu/props/volume-4/data/';
const installationPath = 'docs/trainer-installation-verification.json';
const refinedPath = 'docs/trainer-low-advance-wake-verification.json';
const publishedPath = 'docs/trainer-installation-published-benchmark.json';
const wingTablePath = 'simulation/data/trainer-ground-effect-v1.json';
const installationTablePath = 'simulation/data/trainer-installation-v1.json';
const reference = read(path.join(repo,installationPath));
const refined = read(path.join(repo,refinedPath));
for (const [file,digest] of Object.entries({...reference.sourceSha256,...refined.sourceSha256})) {
  assert.equal(fileHash(path.join(repo,file)),digest,'Stale trainer evidence: '+file);
}
const {files} = trainerResearchInputs(searchDirectory);

function readMeasuredRuns() {
  return [[630,3040],[631,4030],[632,5007],[633,5042],[634,5993],[635,6044]].map(([id,rpm])=>{
    const filename = 'apce_12x6_0'+id+'od_'+rpm+'.txt';
    const local = path.join(dataDirectory,filename);
    const [header,...lines] = readFileSync(local,'utf8').trim().split(/\r?\n/);
    assert.deepEqual(header.trim().split(/\s+/),['J','CT','CP','eta']);
    const rows = [...new Map(lines.map(line=>{
      const numbers = line.trim().split(/\s+/).map(Number);
      assert.ok(numbers.length===4 && numbers.every(Number.isFinite),line);
      const [advanceRatio,ct,cp] = numbers;
      return [advanceRatio,{advanceRatio,ct,cp}];
    })).values()].sort((a,b)=>a.advanceRatio-b.advanceRatio);
    return {rpm,rows,url:uiucUrl+filename,sha256:fileHash(local)};
  });
}

function solveIncreasing(fn,target,lo,hi) {
  assert.ok(fn(lo)<=target && fn(hi)>=target,'Target outside the bracket.');
  for (let i=0;i<40;i++) {
    const midpoint = (lo+hi)/2;
    if (fn(midpoint)<target) lo = midpoint;
    else hi = midpoint;
  }
  return (lo+hi)/2;
}

const measured = readMeasuredRuns();
const si = (rpm,ct,cp,advanceRatio)=>{
  const n = rpm/60;
  return {rpm,advanceRatio,airspeedMs:advanceRatio*n*diameterM,
    thrustN:ct*densityKgM3*n**2*diameterM**4,shaftPowerW:cp*densityKgM3*n**3*diameterM**5};
};
const dayton = [[4971,20.70,20.23,.843,.0747],[5433,21.21,20.63,1.125,.1018],
  [6602,22.19,21.31,2.136,.1647],[7802,22.67,21.52,3.317,.2435]].map(([rpm,tunnelMph,correctedMph,thrustLbf,torqueLbfFt])=>({
    rpm,airspeedMs:tunnelMph*.44704,correctedAirspeedMs:correctedMph*.44704,thrustN:thrustLbf*4.4482216152605,
    shaftPowerW:torqueLbfFt*1.3558179483314*rpm*Math.PI/30,
  }));

function fromReferenceThrust({radiusM,axialMs,xOverDiameter,rpm,thrustN}) {
  const inducedMs = Math.sqrt(axialMs**2/4+thrustN/(2*densityKgM3*Math.PI*radiusM**2))-axialMs/2;
  const distanceM = xOverDiameter*2*radiusM;
  const wake = axialWakeAt(distanceM,radiusM,axialMs,inducedMs);
  const delta = wakeProfileAt({distanceM,propellerRadiusM:radiusM,axialMs,rpm,wake});
  return normalizedRadius=>axialMs+delta(normalizedRadius*radiusM);
}

function speedEvidence() {
  const paired = read(path.join(repo,publishedPath)).propwash;
  const c = paired.conditions;
  const predict = fromReferenceThrust({radiusM:c.radiusM,axialMs:c.speedMs,xOverDiameter:c.xOverDiameter,
    rpm:c.rpm,thrustN:c.measuredThrustN});
  const pairedRows = paired.rows.map(row=>({radius:row.rOverPropellerRadius,
    measuredMs:row.measuredVelocityRatio*c.speedMs,predictedMs:predict(row.rOverPropellerRadius)}));

  const low = LOW_ADVANCE_WAKE, radiusM = low.diameterM/2, axialMs = low.freestreamMs;
  const parameters = {radiusM,axialMs,xOverDiameter:low.stationXOverDiameter,rpm:low.rpm};
  const fitRadii = low.observed.filter(([radius])=>!low.reservedRadii.includes(radius));
  const target = fitRadii.reduce((sum,[,velocityRatio])=>sum+axialMs*(velocityRatio-1),0);
  const totalIncrease = thrustN=>{
    const predict = fromReferenceThrust({...parameters,thrustN});
    return fitRadii.reduce((sum,[radius])=>sum+predict(radius)-axialMs,0);
  };
  const fittedThrustN = solveIncreasing(totalIncrease,target,0,4);
  const fitted = fromReferenceThrust({...parameters,thrustN:fittedThrustN});
  return {paired:{source:paired.source,conditions:c,rows:pairedRows},
    enac:{source:low.source,conditions:parameters,pairedThrustMeasurement:false,
      // Figure 5(b,c) use the same eight spoke angles as Figure 5(a).
      // These are dimensional observations, with no fitted amplitude.
      fasterSurveyPlanes:[
        {figure:'5(b)',freestreamMs:6.8,centerlineMs:6.8*1.881,speedAtPointFourRMs:6.8*2.381,peakSampleMs:6.8*2.381},
        {figure:'5(c)',freestreamMs:10.1,centerlineMs:10.1*1.095,speedAtPointFourRMs:10.1*1.328,peakSampleMs:10.1*1.436},
      ].map(row=>({...row,advanceRatio:row.freestreamMs/(low.rpm/60*low.diameterM)})),
      // This amplitude comes from the wake observations. It is not a thrust measurement.
      fittedEquivalentThrustN:fittedThrustN,
      fittedEquivalentCt:fittedThrustN/(densityKgM3*(low.rpm/60)**2*low.diameterM**4),
      rows:low.observed.map(([radius,ratio])=>({radius,measuredMs:ratio*axialMs,fittedMs:fitted(radius),
        usedForAmplitude:!low.reservedRadii.includes(radius)}))}};
}

const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch','trainer-low-advance-wake.runtime.patch'];
const results = await withTrainerRuntime('trainer-propwash-strength-',patches,async runtime=>{
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmTakeoff} = await fly('calm-takeoff');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {bodyToWorld} = await fly('rigid-body');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const stock = createCalmTakeoff(bench);
  const sameShaftPower = data=>{
    const {airspeedMs,shaftPowerW,thrustN} = data;
    const motor = stock.propulsion;
    const throttle = shaftPowerW/(motor.motorEfficiency*motor.ratedElectricalPowerW);
    assert.ok(throttle>0 && throttle<=1);
    const state = {timeS:0,positionWorldM:[0,0,0],velocityWorldMs:[airspeedMs,0,0],
      orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0]};
    const modelThrustN = propulsionLoads(motor,state,stock.environment,throttle).thrustN;
    return {modelThrustN,errorPct:100*(modelThrustN/thrustN-1)};
  };
  const uiucSelected = measured.flatMap(run=>run.rows.map(c=>si(run.rpm,c.ct,c.cp,c.advanceRatio))
    .filter(row=>row.thrustN>0&&row.shaftPowerW>0&&(row.airspeedMs>=8.5&&row.airspeedMs<=11 ||
      row.advanceRatio>=.16&&row.advanceRatio<=.22))
    .map(row=>({...row,...sameShaftPower(row)})));
  const daytonRows = dayton.map(row=>({...row,...sameShaftPower(row),
    atCorrectedTunnelSpeed:sameShaftPower({...row,airspeedMs:row.correctedAirspeedMs})}));
  const settings = {groundEffectTable:read(path.join(repo,wingTablePath)),installationTable:read(path.join(repo,installationTablePath))};
  const stateChecks = refined.cases.flatMap(c=>c.runs.map((run,index)=>{
    const old = reference.cases.find(entry=>entry.id===c.id).runs[index];
    const frozen = old.terminal, achieved = old.terminalLoad.controls;
    const model = createCalmTakeoff(bench,{...settings,powerLimitW:run.powerLimitW,
      installationOptions:{tailGroundEffect:c.id!=='propwash',propwash:true}});
    assert.equal(model.controller.rotationSpeedMs,11);
    const loads = throttle=>{
      const motor = propulsionLoads(model.propulsion,frozen,model.environment,throttle);
      const air = calibratedAirLoads(bench.air,frozen,model.environment,{...achieved,throttle});
      const upward = force=>-bodyToWorld(frozen.orientationBodyToWorld,force)[2];
      return {...motor,verticalMarginN:upward(air.forceBodyN)+upward(motor.forceBodyN)-bench.body.massKg*bench.gravityMs2};
    };
    const baseline = loads(achieved.throttle);
    assert.ok(Math.abs(baseline.verticalMarginN-run.previousAtSameState.netUpWithoutWheelsN)<1e-8);
    const zeroMargin = loads(solveIncreasing(t=>loads(t).verticalMarginN,0,0,achieved.throttle));
    const {axialAirspeedMs:airspeedMs,shaftPowerW,rpm} = baseline;
    const available = measured.find(row=>row.rpm===5993).rows;
    function coefficients(j) {
      const upper = available.findIndex(row=>row.advanceRatio>=j);
      assert.ok(upper>0,'Coefficient query outside the measured J range.');
      const low = available[upper-1], high = available[upper];
      const fraction = (j-low.advanceRatio)/(high.advanceRatio-low.advanceRatio);
      return ['ct','cp'].map(key=>low[key]+fraction*(high[key]-low[key]));
    }
    // Engineering sensitivity only. Keep the measured 5993 RPM coefficient
    // curve and use similarity scaling beyond its measured RPM to match power.
    const atRpm = targetRpm=>{
      const j = airspeedMs/(targetRpm/60*diameterM);
      return si(targetRpm,...coefficients(j),j);
    };
    const powerMatchedRpm = solveIncreasing(n=>atRpm(n).shaftPowerW,shaftPowerW,7000,11000);
    const atModelRpm = atRpm(rpm);
    return {case:c.id,contactStepS:old.integration.maxSubstepS,airspeedMs,rotationTriggerMs:11,rpm,shaftPowerW,
      thrustN:baseline.thrustN,verticalMarginN:baseline.verticalMarginN,zeroMarginThrustN:zeroMargin.thrustN,
      thrustReductionPct:100*(1-zeroMargin.thrustN/baseline.thrustN),curveScaledToModelRpm:atModelRpm,
      curveScaledToModelShaftPower:atRpm(powerMatchedRpm)};
  }));
  return {uiucSelected,daytonRows,stateChecks};
});

const inputs = [installationPath,refinedPath,publishedPath,'scripts/benchmark-trainer-propwash-strength.mjs'];
const report = {schemaVersion:1,trainerValidated:false,problem4Closed:false,
  uiuc:{reference:'https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html',diameterM,densityKgM3,
    sources:measured.map(({rows,...source})=>source),rows:results.uiucSelected},
  dayton:{reference:'https://core.ac.uk/download/pdf/232840905.pdf',table:15,rows:results.daytonRows},
  wake:speedEvidence(),fixedStateSensitivity:results.stateChecks,
  sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
writeFileSync(output,JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({uiucPoints:report.uiuc.rows.length,daytonHighestPower:report.dayton.rows.at(-1),
  fixedStates:report.fixedStateSensitivity.filter(row=>row.contactStepS===.0005)}));
