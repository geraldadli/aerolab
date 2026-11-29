import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {readFileSync,writeFileSync,mkdirSync,copyFileSync} from 'node:fs';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {calibratedAirLoads} from '../simulation/runtime/calibrated-air.js';
import {airRelativeVelocityBody,bodyToWorld,eulerFromQuaternion} from '../simulation/runtime/rigid-body.js';
import {add,cross,dot,scale} from '../simulation/runtime/ground-math.js';

const root = new URL('../',import.meta.url);
const read = path => readFileSync(new URL(path,root));
const digest = data => createHash('sha256').update(data).digest('hex');

function evidence(path) {
  const bytes = read(path);
  const report = JSON.parse(bytes);
  assert.equal(report.passes ?? report.passed,true,`Verification failed: ${path}`);
  assert.ok(Object.keys(report.sourceSha256).length,`Missing source manifest: ${path}`);
  for (const [source,expected] of Object.entries(report.sourceSha256)) {
    assert.equal(digest(read(source)),expected,`Stale verification source: ${source}`);
  }
  return {report,sha256:digest(bytes)};
}

const calm = evidence('docs/flight-climb-verification.json');
const calmSite = evidence('docs/flight-site-verification.json');
assert.equal(calmSite.report.sourceSha256['docs/flight-climb-verification.json'],calm.sha256);
const windy = evidence('docs/flight-crosswind-takeoff-verification.json');

function exportLoads(row,environment) {
  // The short ground trace omits aero vectors. Evaluate the same load model at
  // the accepted state and achieved actuator positions, without integrating.
  const aeroBodyN = row.air.forceBodyN ?? calibratedAirLoads(calibrated.air,row.state,environment,row.actuators).forceBodyN;
  const thrustBodyN = row.propulsion.forceBodyN;
  const wheelsWorldN = (row.contacts??[]).reduce((total,contact)=>add(total,contact.forceWorldN),[0,0,0]);
  const weightWorldN = [0,0,calibrated.body.massKg*calibrated.gravityMs2];
  const velocity = airRelativeVelocityBody(row.state,environment.windWorldMs);
  const speed = Math.hypot(...velocity);
  const longitudinalSpeed = Math.hypot(velocity[0],velocity[2]);
  const dragAxis = speed>0 ? scale(velocity,-1/speed) : [-1,0,0];
  // Positive lift is body-up at level incidence. At pure side flow use
  // body-up directly; it remains perpendicular to the incoming flow.
  const liftAxis = longitudinalSpeed>0 ? [velocity[2]/longitudinalSpeed,0,-velocity[0]/longitudinalSpeed] : [0,0,-1];
  const sideAxis = cross(liftAxis,dragAxis);
  const rotate = force => bodyToWorld(row.state.orientationBodyToWorld,force);
  return {
    solverLoads: {aeroBodyN,thrustBodyN,wheelsWorldN,weightWorldN},
    forcesWorldN: {
      lift:rotate(scale(liftAxis,dot(aeroBodyN,liftAxis))),
      drag:rotate(scale(dragAxis,dot(aeroBodyN,dragAxis))),
      side:rotate(scale(sideAxis,dot(aeroBodyN,sideAxis))),
      thrust:rotate(thrustBodyN),
      weight:weightWorldN,
      wheels:wheelsWorldN,
    },
  };
}

function exportRun(run,site,windMs,sourceSha256,sourceFilesSha256) {
  assert.ok(run.ok && run.fullyCalibrated && run.clearance.cleared && site.ok);
  assert.equal(run.baseline.environment.windWorldMs[1],windMs);
  if (windMs!==0) assert.deepEqual(run.baseline.environment,run.climbEnvironment);
  const liftoffS = run.baseline.liftoff.timeBracketS[1];
  const obstaclePassedS = site.passages[0].timeBracketS[1];
  const environment = run.baseline.environment;
  const trace = run.trace.map(row => ({
    timeS:row.timeS,
    phase:row.timeS>=run.baseline.state.timeS?'climb':row.timeS>=liftoffS?'liftoff':row.phase==='rotate'?'rotation':'ground',
    state:row.state,
    airspeedMs:row.airspeedMs,
    attitudeDeg:eulerFromQuaternion(row.state.orientationBodyToWorld).map(angle=>angle*180/Math.PI),
    actuators:row.actuators,
    energyWh:row.energyWh,
    ...exportLoads(row,environment),
    clearance: {
      minimumHeightM:row.clearance.minimumHeightM,
      lowestPointWorldM:row.clearance.lowestPointWorldM,
    },
  }));
  return {
    schemaVersion:1,windMs,sourceSha256,modelVersion:run.modelVersion,
    measuredValidation:false,site:site.site,envelope:run.envelope,trace,
    simulation:{
      aircraftId:calibrated.air.trainer.data.model.id,
      missionId:'takeoff-departure',
      environment,integration:run.integration,
      options:{takeoffCrosswindMs:windMs,maxSubstepS:run.integration.maxSubstepS,airStepS:run.integration.airStepS},
      initialState:run.trace[0].state,
      controllers:{takeoff:run.baseline.controller,climb:run.controller,path:run.pathGuidance,windCompensation:run.windCompensation},
      missions:{takeoff:run.baseline.mission,climb:run.mission},
      actuatorLimits:run.baseline.actuatorLimits,
      modelSources:run.baseline.modelSources,
      sourceFilesSha256,
    },
    rotationS:run.baseline.rotation.timeS,liftoffS,obstaclePassedS,
    minimumLateralMarginM:site.minimumLateralMarginM,
  };
}

const product = new URL('dist/trainer-view/',root);
const scenarios = [
  ['calm',exportRun(calm.report.runs[0],calmSite.report.runs[0].assessment,0,calmSite.sha256,calm.report.sourceSha256)],
  ...[[-.1,'from-right'],[.1,'from-left']].map(([windMs,id]) => {
    const entry = windy.report.cases.find(item => item.wind===windMs);
    assert.ok(entry?.accepted && entry.continuousHandoff && entry.stages.every(stage=>stage.passed));
    return [id,exportRun(entry.run,entry.assessment.site,windMs,windy.sha256,windy.report.sourceSha256)];
  }),
];
for (const [id,run] of scenarios) {
  assert.ok(run.trace.at(-1).timeS>=run.obstaclePassedS);
  assert.deepEqual([...new Set(run.trace.map(row=>row.phase))],['ground','rotation','liftoff','climb']);
  console.log(`${id}: ${run.trace.length} exact poses, liftoff ${run.liftoffS.toFixed(2)} s, obstacle ${run.obstaclePassedS.toFixed(2)} s`);
}

// Ship only compact traces and the two modules used by the development replay.
for (const file of ['preview/replay-model.js','runtime/rigid-body.js']) {
  mkdirSync(new URL(file.split('/')[0]+'/',product),{recursive:true});
  copyFileSync(new URL('simulation/'+file,root),new URL(file,product));
}
for (const [id,run] of scenarios) writeFileSync(new URL(id+'.json',product),JSON.stringify(run)+'\n');
