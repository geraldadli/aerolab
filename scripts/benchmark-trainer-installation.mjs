import assert from 'node:assert/strict';
import {spawnSync} from 'node:child_process';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {axialWakeAt,applyTrainerInstallation,createTrainerInstallation} from '../simulation/runtime/trainer-installation.js';
import {fileHash,read,repo} from './stage-trainer-research.mjs';

const [python='python',output=path.join(repo,'docs/trainer-installation-published-benchmark.json')] = process.argv.slice(2);
const archivedPath = 'simulation/data/trainer-installation-v1.json';
const archived = read(path.join(repo,archivedPath));
const sources = {
  tail:'https://ntrs.nasa.gov/api/citations/19930087640/downloads/19930087640.pdf',
  wake:'https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf',
};
const rms = errors=>Math.sqrt(errors.reduce((sum,value)=>sum+value**2,0)/errors.length);

function benchmarkTail() {
  // NACA TN 845, Fig. 5. Solid contours for the plain rectangular wing.
  // Each row is x/semispan, probe height/semispan, and downwash in degrees.
  const contours = [[.8,.067,.6],[.8,.140,1.2],[1,.078,.6],[1,.170,1.2],[1,.301,1.8]];
  const spanM = 60*.0254, chordM = 10*.0254, wingLiftCoefficient = 1, speedMs = 50*.44704;
  const heightOverSpan = chordM/spanM;
  const normalizedCirculation = spawnSync(python,['-c',[
    'import json, sys, numpy as np',
    'sys.path.insert(0, "simulation")',
    'from generate_trainer_installation import wing_circulation',
    'span, chord, cl = map(float,sys.argv[1:])',
    'edges, free = wing_circulation(np.full(40,chord),span,None,2*np.pi)',
    '_, near = wing_circulation(np.full(40,chord),span,chord,2*np.pi)',
    'incidence = cl*chord/(2*near.mean())',
    'print(json.dumps([edges.tolist(), free.tolist(), near.tolist(), incidence]))',
  ].join('\n'),spanM,chordM,wingLiftCoefficient],{cwd:repo,encoding:'utf8'});
  assert.equal(normalizedCirculation.status,0,normalizedCirculation.error?.message??normalizedCirculation.stderr);
  const [edges,free,near,incidence] = JSON.parse(normalizedCirculation.stdout);
  // Match the observed total lift, then check the downwash at withheld points.
  // Only the downwash diagnostics are used. There is no tail in this probe test.
  const aircraft = {search:{candidateId:'naca-tn-845-fig-5'},geometry:archived.geometry,
    momentReferenceBodyM:archived.momentReferenceBodyM,spanM,chordM,controls:{hingeFractions:archived.hinges}};
  const table = {...archived,candidateId:aircraft.search.candidateId,wingWake:{pointBodyM:[0,0,0],projectedSpanM:spanM,
    wingIncidenceDeg:incidence*180/Math.PI,sectionZeroLiftDeg:0,wingAreaM2:spanM*chordM,
    stripEdgesM:edges,freeCirculationPerSpeedPerRadM:free,circulationRows:[[heightOverSpan,...near]]}};
  const state = {timeS:0,positionWorldM:[0,0,-chordM],orientationBodyToWorld:[1,0,0,0],
    angularVelocityBodyRadS:[0,0,0],velocityWorldMs:[speedMs,0,0]};
  const environment = {densityKgM3:1.225,windWorldMs:[0,0,0]};
  const rows = contours.map(([aftOverSemispan,heightOverSemispan,measuredDeg])=>{
    const station = [-aftOverSemispan*spanM/2,0,chordM-heightOverSemispan*spanM/2];
    const surfaces = {...archived.surfaces,horizontalTail:{...archived.surfaces.horizontalTail,pointM:station}};
    const model = createTrainerInstallation(aircraft,{...table,surfaces},null,{tailGroundEffect:true,propwash:false});
    const load = applyTrainerInstallation(model,state,environment,{elevatorDeg:0,rudderDeg:0},
      {forceBodyN:[0,0,0],momentBodyNm:[0,0,0],calibrationWeight:1,airspeedMs:speedMs});
    const degrees = speed=>Math.atan2(speed,speedMs)*180/Math.PI;
    const predictedDeg = degrees(load.installation.nearDownwashMs);
    return {aftOverSemispan,heightOverSemispan,measuredDeg,predictedDeg,errorDeg:predictedDeg-measuredDeg,
      predictedFreeAirDeg:degrees(load.installation.freeDownwashMs)};
  });
  return {source:sources.tail,figure:'5, solid contours',conditions:{spanM,chordM,speedMs,wingLiftCoefficient,wingHeightM:chordM,
    strips:40,sectionSlopePerRad:2*Math.PI},estimatedPlotHeightReadoutOverSemispan:.01,
    sourceReportedTypicalAngleAccuracyDeg:.25,metric:'Absolute downwash angle at the probe',
    rmseDeg:rms(rows.map(row=>row.errorDeg)),rows};
}

function axialSpeedAtProbe({radiusM,speedMs,measuredThrustN,assumedDensityKgM3},xOverDiameter,rOverPropellerRadius) {
  const inducedMs = Math.sqrt(speedMs**2/4+measuredThrustN/(2*assumedDensityKgM3*Math.PI*radiusM**2))-speedMs/2;
  const wake = axialWakeAt(xOverDiameter*2*radiusM,radiusM,speedMs,inducedMs);
  // Same radial taper as applyTrainerInstallation, evaluated at probe locations.
  const edge = Math.max(0,Math.min(1,(rOverPropellerRadius*radiusM/wake.radiusM-.75)/.5));
  const weight = 1-edge*edge*(3-2*edge);
  return speedMs+wake.speedIncreaseMs*weight;
}

function benchmarkPropwash() {
  // Figure 27(a), unmarked 36 ft/s curve. Thrust comes from the independent load
  // cell measurement in Table 1. The bench motor model is bypassed.
  const radiusM = 9*.0254/2, speedMs = 36*.3048, rpm = 5000;
  const conditions = {propeller:'DA4002 9 x 6.75 in',radiusM,speedMs,rpm,assumedDensityKgM3:1.225,
    measuredThrustN:5.84*.278013850953781,xOverDiameter:.5,advanceRatio:speedMs/(rpm/60*radiusM*2)};
  const observations = [[0,.73],[.10,.73],[.25,.97],[.50,1.22],[.75,1.28],[.90,1.31],[1.10,1.01]];
  const rows = observations.map(([rOverPropellerRadius,measuredVelocityRatio])=>{
    const predictedVelocityRatio = axialSpeedAtProbe(conditions,conditions.xOverDiameter,rOverPropellerRadius)/speedMs;
    return {rOverPropellerRadius,measuredVelocityRatio,predictedVelocityRatio,
      errorRatio:predictedVelocityRatio-measuredVelocityRatio};
  });
  return {source:sources.wake,figure:'27(a), 36 ft/s curve; Table 1, load-cell thrust',
    conditions,estimatedPlotVelocityRatioReadout:.02,
    rmseVelocityRatio:rms(rows.map(row=>row.errorRatio)),rows};
}

function benchmarkStaticPropwash() {
  // Figure 17(a), blue and green curves. The paper gives static CT at 9000 RPM.
  const diameterM = 4.2*.0254, rpm = 9000, assumedDensityKgM3 = 1.225, measuredThrustCoefficient = .082;
  const measuredThrustN = measuredThrustCoefficient*assumedDensityKgM3*(rpm/60)**2*diameterM**4;
  const conditions = {propeller:'APC Sport 4.2 x 2 in',radiusM:diameterM/2,speedMs:0,
    rpm,assumedDensityKgM3,measuredThrustCoefficient,measuredThrustN};
  const observations = [[.5,0,16],[.5,.4,28],[3,.4,18],[3,1.1,5.5]];
  const rows = observations.map(([xOverDiameter,rOverPropellerRadius,measuredFeetPerS])=>{
    const measuredMs = measuredFeetPerS*.3048;
    const predictedMs = axialSpeedAtProbe(conditions,xOverDiameter,rOverPropellerRadius);
    return {xOverDiameter,rOverPropellerRadius,measuredFeetPerS,measuredMs,predictedMs,errorMs:predictedMs-measuredMs};
  });
  return {source:sources.wake,figure:'17(a), blue and green curves; static CT from Figure 16 and Section IV-A',
    conditions,estimatedPlotFeetPerSReadout:1,rmseMs:rms(rows.map(row=>row.errorMs)),rows};
}

const tail = benchmarkTail(), propwash = benchmarkPropwash(), staticPropwash = benchmarkStaticPropwash();
const inputs = [archivedPath,'simulation/runtime/trainer-installation.js','simulation/generate_trainer_installation.py',
  'scripts/benchmark-trainer-installation.mjs'];
const evidence = {schemaVersion:1,problem4Closed:false,trainerValidated:false,tail,propwash,staticPropwash,
  sourceSha256:Object.fromEntries(inputs.map(file=>[file,fileHash(path.join(repo,file))]))};
writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
console.log(JSON.stringify({tail,propwash,staticPropwash},null,2));
