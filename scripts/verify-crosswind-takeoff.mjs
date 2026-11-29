import {createHash} from 'node:crypto';
import {readFileSync,readdirSync,writeFileSync} from 'node:fs';
import {calibrated} from '../tests/helpers/calibration-cases.mjs';
import {runCalmTakeoff} from '../simulation/runtime/calm-takeoff.js';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {assessCrosswindClimb} from '../simulation/runtime/crosswind-assessment.js';
import {assessFlightSite,createFlightSite} from '../simulation/runtime/flight-site.js';
import {airRelativeVelocityBody} from '../simulation/runtime/rigid-body.js';
import {ACTUATOR_LIMITS} from '../simulation/runtime/flight-actuators.js';
import {verifyTrimTrace} from './verify-trim-trace.mjs';

const root = new URL('../',import.meta.url);
const model = createCalmClimb(calibrated);
const site = createFlightSite();
const winds = [-.10,.10];
const gates = {liftoffTimeS:.02,relativeDistance:.005,positionM:.02,rateRadS:.002,
  clearanceTimeS:.02,clearanceDistanceM:.05,obstacleTimeS:.02,settleTimeS:.02};
const same = (a,b) => JSON.stringify(a)===JSON.stringify(b);
const hash = data => createHash('sha256').update(data).digest('hex');

function groundCheck(trace,wind) {
  const siteResult = assessFlightSite(model.envelope,site,trace);
  const mission = model.mission;
  const errors = [];
  if (siteResult.failure) errors.push(siteResult.failure.message);
  for (const [i,row] of trace.entries()) {
    const prior = trace[i-1];
    if (row.airspeedMs!==Math.hypot(...airRelativeVelocityBody(row.state,[0,wind,0]))) errors.push('Inconsistent takeoff airspeed.');
    if (Math.abs(row.state.positionWorldM[1])>mission.maxCrossTrackM||
        Math.abs(row.bankDeg)>mission.maxBankDeg||Math.abs(row.headingDeg)>mission.maxHeadingDeg) errors.push('Straight flight limits exceeded.');
    if (row.state.positionWorldM[0]>model.takeoff.mission.maxRunwayDistanceM) errors.push('Takeoff runway distance exceeded.');
    if (row.phase!=='accelerate'&&row.air.calibrationWeight!==1) errors.push('Uncalibrated rotation or liftoff.');
    if (row.propulsion.electricalPowerW>model.takeoff.propulsion.powerLimitW||row.energyWh>model.takeoff.propulsion.usableBatteryWh) errors.push('Exceeded propulsion or battery limit.');
    if (row.contacts.some(wheel => wheel.normalN<0||wheel.frictionPowerW>1e-10)) errors.push('Invalid normal load or friction work.');
    if (Object.values(row.actuatorStatus?.saturated??{}).some(Boolean)) errors.push('Control request saturated.');
    for (const [key,limit] of Object.entries(ACTUATOR_LIMITS)) {
      const value = row.actuators[key];
      if (!Number.isFinite(value)||value<limit.min||value>limit.max) errors.push(`Invalid ${key} position.`);
      if (prior&&Math.abs(value-prior.actuators[key])>limit.rate*(row.timeS-prior.timeS)+1e-9) errors.push(`Exceeded ${key} rate limit.`);
    }
  }
  return {errors:[...new Set(errors)],minimumLateralMarginM:siteResult.minimumLateralMarginM,siteFailure:siteResult.failure};
}

function checkStage(trace,baseline,wind,checkpoint) {
  if (trace.length<2) return {checkpoint,passed:false,errors:['Checkpoint was not reached.'],state:null};
  const row = trace.at(-1);
  const result = groundCheck(trace,wind);
  if (checkpoint==='acceleration'&&!(
    row.phase==='accelerate'&&row.airspeedMs>=8.5&&trace.every(r=>r.contacts.every(w=>w.normalN>0))
  )) result.errors.push('Acceleration did not reach 8.5 m/s with all wheels loaded.');
  if (checkpoint==='rotation'&&!(
    row.phase==='rotate'&&baseline.rotation?.airspeedMs>=model.takeoff.controller.rotationSpeedMs&&
    row.timeS>baseline.rotation.timeS&&row.pitchDeg>.25&&row.actuators.elevatorDeg<0&&
    row.contacts.some(w=>w.id==='nose'&&w.gapM>.001&&w.normalN===0)&&
    row.contacts.some(w=>w.id.startsWith('main')&&w.normalN>0)
  )) result.errors.push('Rotation did not lift the nose with the mains still loaded.');
  if (checkpoint==='liftoff') {
    const {liftoff,rotationEstablished,mission} = baseline;
    const firstSeparation = trace.findIndex(r=>r.contacts.every(w=>w.gapM>0&&w.normalN===0));
    if (!(baseline.ok&&baseline.diagnostics.calibratedRotation&&rotationEstablished&&liftoff&&firstSeparation>0&&
      rotationEstablished.timeS<liftoff.timeBracketS[1]&&trace[firstSeparation].timeS===liftoff.timeBracketS[1]&&
      trace[firstSeparation-1].timeS===liftoff.timeBracketS[0]&&
      trace.slice(firstSeparation).every(r=>r.contacts.every(w=>w.gapM>0&&w.normalN===0))&&
      !baseline.events.some(e=>e.type==='contact'&&e.timeBracketS[1]>liftoff.timeBracketS[1])&&
      row.timeS-liftoff.timeBracketS[1]>=mission.continuousAirborneS&&
      -row.state.positionWorldM[2]>=mission.cgHeightM&&row.state.velocityWorldMs[2]<0&&
      row.contacts.every(w=>w.gapM>=mission.wheelGapM))) {
      result.errors.push('Physical liftoff or continuous wheel separation failed.');
    }
  }
  return {...result,checkpoint,passed:result.errors.length===0,state:row.state,airspeedMs:row.airspeedMs};
}

const stageStops = winds.map(wind => ({wind,runs:['acceleration','rotation'].map(stopAfter =>
  runCalmTakeoff(model.takeoff,{takeoffCrosswindMs:wind,stopAfter}))}));
const cases = [];
const refinements = [];

for (const [maxSubstepS,airStepS] of [[.0005,.0025],[.00025,.00125],[.000125,.000625]]) {
  for (const wind of winds) {
    const run = runCalmClimb(model,{takeoffCrosswindMs:wind,maxSubstepS,airStepS});
    const {baseline} = run;
    const grounded = run.trace.filter(r=>r.phase!=='climb');
    const stages = [
      checkStage(grounded.slice(0,grounded.findIndex(r=>r.airspeedMs>=8.5)+1),baseline,wind,'acceleration'),
      checkStage(grounded.filter(r=>r.timeS<=baseline.rotationEstablished?.timeS),baseline,wind,'rotation'),
      checkStage(grounded,baseline,wind,'liftoff'),
    ];
    const {clearance,...handoff} = grounded.at(-1);
    const {runs:independentStops} = stageStops.find(c=>c.wind===wind);
    const independentStopsMatch = maxSubstepS!==.0005||independentStops.every((stop,i)=>
      stop.ok&&same(stop.state,stages[i].state)&&same(stop.trace,grounded.slice(0,stop.trace.length).map(({clearance,...row})=>row)));
    const continuousHandoff = baseline.environment===run.climbEnvironment&&
      handoff.state===baseline.state&&handoff.actuators===baseline.actuators&&handoff.energyWh===baseline.energyWh&&
      run.crosswindExperiment.windStartTimeS===0&&run.crosswindExperiment.entryTimeS===handoff.timeS&&
      run.trace[grounded.length]?.timeS-handoff.timeS<=.01000001&&
      run.trace.slice(grounded.length).every(row=>
        row.airspeedMs===Math.hypot(...airRelativeVelocityBody(row.state,baseline.environment.windWorldMs)));
    const assessment = assessCrosswindClimb(run);
    const compensation = verifyTrimTrace(run);
    const accepted = independentStopsMatch&&continuousHandoff&&stages.every(s=>s.passed)&&assessment.accepted&&compensation.valid;
    const summary = {wind,accepted,stages,independentStopsMatch,continuousHandoff,assessment,compensation,
      integration:run.integration,liftoff:baseline.liftoff,rotation:baseline.rotation,
      clearanceEvent:run.clearanceEvent,state:run.state,reason:run.reason};
    console.log(JSON.stringify({wind,maxSubstepS,airStepS,accepted,stages:stages.map(s=>({stage:s.checkpoint,passed:s.passed,errors:s.errors})),
      independentStopsMatch,continuousHandoff,climb:assessment.reasons,settleTimeS:assessment.settleTimeS}));
    if (maxSubstepS===.0005) cases.push({...summary,run});
    else refinements.push(summary);
  }
}

function compare(a,b) {
  if (!a.accepted||!b.accepted) return {wind:a.wind,maxSubstepS:a.integration.maxSubstepS,passed:false,reason:'A run failed its stage or climb checks.'};
  const maximumDifference = (x,y) => Math.max(...x.map((value,i)=>Math.abs(value-y[i])));
  const relativeDistance = (x,y) => Math.abs(x-y)/Math.abs(y);
  const eventDifference = (x,y) => x&&y ? Math.abs(x.timeBracketS[1]-y.timeBracketS[1]) : null;
  const aStop = a.stages[2].state;
  const bStop = b.stages[2].state;
  const values = {
    liftoffTimeS:eventDifference(a.liftoff,b.liftoff),
    relativeDistance:a.liftoff&&b.liftoff ? Math.max(
      relativeDistance(a.liftoff.positionWorldM[0],b.liftoff.positionWorldM[0]),
      relativeDistance(aStop.positionWorldM[0],bStop.positionWorldM[0])) : null,
    positionM:Math.max(maximumDifference(aStop.positionWorldM,bStop.positionWorldM),maximumDifference(a.state.positionWorldM,b.state.positionWorldM)),
    rateRadS:Math.max(maximumDifference(aStop.angularVelocityBodyRadS,bStop.angularVelocityBodyRadS),
      maximumDifference(a.state.angularVelocityBodyRadS,b.state.angularVelocityBodyRadS)),
    clearanceTimeS:eventDifference(a.clearanceEvent,b.clearanceEvent),
    clearanceDistanceM:a.clearanceEvent&&b.clearanceEvent ? Math.abs(a.clearanceEvent.positionWorldM[0]-b.clearanceEvent.positionWorldM[0]) : null,
    obstacleTimeS:eventDifference(a.assessment.site.passages?.[0],b.assessment.site.passages?.[0]),
    settleTimeS:a.assessment.settleTimeS===null||b.assessment.settleTimeS===null ? null : Math.abs(a.assessment.settleTimeS-b.assessment.settleTimeS),
  };
  const stageClassificationsAgree = a.stages.every((stage,i)=>stage.passed===b.stages[i].passed);
  return {wind:a.wind,maxSubstepS:a.integration.maxSubstepS,...values,stageClassificationsAgree,
    passed:stageClassificationsAgree&&a.accepted===b.accepted&&Object.entries(gates).every(([key,limit])=>Number.isFinite(values[key])&&values[key]<=limit)};
}

const differences = winds.flatMap(wind => {
  const fine = refinements.find(c=>c.wind===wind&&c.integration.maxSubstepS===.000125);
  return [cases.find(c=>c.wind===wind),refinements.find(c=>c.wind===wind&&c.integration.maxSubstepS===.00025)].map(c=>compare(c,fine));
});
const passed = [...cases,...refinements].every(c=>c.accepted)&&differences.every(d=>d.passed);
const paths = [
  ...readdirSync(new URL('simulation/runtime/',root)).filter(p=>p.endsWith('.js')).map(p=>'simulation/runtime/'+p),
  'simulation/data/trainer-3d-v1.json','simulation/data/trainer-low-re-v1.json','scripts/verify-trim-trace.mjs',
  'tests/helpers/calibration-cases.mjs','tests/crosswind-takeoff.test.mjs','scripts/verify-crosswind-takeoff.mjs',
];
const sourceSha256 = Object.fromEntries(paths.map(path=>[path,hash(readFileSync(new URL(path,root)))]));
const report = {schemaVersion:1,passed,gates,cases,refinements,differences,sourceSha256};
writeFileSync(new URL('docs/flight-crosswind-takeoff-verification.json',root),JSON.stringify(report)+'\n');
console.log(JSON.stringify({passed,differences},null,2));
if (!passed) process.exitCode=1;
