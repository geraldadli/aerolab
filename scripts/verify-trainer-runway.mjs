import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,rankingPath,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const [directory,output=path.join(repo,'docs/trainer-runway-sensitivity.json')] = process.argv.slice(2);
if (!directory) throw new Error('Usage: node scripts/verify-trainer-runway.mjs <candidate-data-directory> [report.json]');
const {ranking,winner,files} = trainerResearchInputs(directory);
const limits = {liftoffTimeS:.02,relativeLiftoffDistance:.005};

await withTrainerRuntime('aerolab-runway-',basePatches,async runtime=>{
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmTakeoff,runCalmTakeoff} = await fly('calm-takeoff');
  const {createTrainerEnvelope} = await fly('aircraft-clearance');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const [high,low] = files.map(read);
  const aircraft = createTrainer3D(high);
  const envelope = createTrainerEnvelope(aircraft);
  const site = createFlightSite();

  function runCase(rollingCoefficient,maxSubstepS) {
    const bench = createCalibratedGround(aircraft,low,{rollingCoefficient});
    const run = runCalmTakeoff(createCalmTakeoff(bench),{maxSubstepS});
    const checks = assessFlightSite(envelope,site,run.trace);
    const separation = run.liftoff && run.events.findLast(event=>event.type==='separation' &&
      event.timeBracketS[1]<=run.liftoff.timeBracketS[1]+1e-8);
    const separationTimeBracketS = separation?.timeBracketS ?? null;
    let separationDistanceEstimateM = null;
    if (separationTimeBracketS) {
      const midpoint = (separationTimeBracketS[0]+separationTimeBracketS[1])/2;
      const index = run.trace.findIndex(row=>row.timeS>=midpoint);
      const [before,after] = run.trace.slice(index-1,index+1);
      const fraction = (midpoint-before.timeS)/(after.timeS-before.timeS);
      separationDistanceEstimateM = before.state.positionWorldM[0]+fraction*
        (after.state.positionWorldM[0]-before.state.positionWorldM[0]);
    }
    const validWheelLoads = run.trace.every(row=>row.contacts.every(c=>c.normalN>=0&&c.frictionPowerW<=1e-10));
    return {maxSubstepS,accepted:run.ok&&!checks.failure&&validWheelLoads&&run.diagnostics.calibratedRotation,
      reason:run.reason,validWheelLoads,siteFailure:checks.failure,
      rotationDistanceM:run.rotation?.positionWorldM[0]??null,liftoffTimeS:run.liftoff?.timeBracketS[1]??null,
      liftoffDistanceM:run.liftoff?.positionWorldM[0]??null,energyAtHandoffWh:run.energyWh,
      separationTimeBracketS,separationDistanceEstimateM,handoffDistanceM:run.state.positionWorldM[0]};
  }

  const cases = [.02,.035,.06].map(rollingCoefficient=>{
    const runs = [.0005,.00025].map(step=>runCase(rollingCoefficient,step));
    const [coarse,fine] = runs;
    const differences = coarse.accepted && fine.accepted ? {
      liftoffTimeS:Math.abs(coarse.liftoffTimeS-fine.liftoffTimeS),
      relativeLiftoffDistance:Math.abs(coarse.liftoffDistanceM-fine.liftoffDistanceM)/fine.liftoffDistanceM,
    } : null;
    const refined = Boolean(differences && Object.entries(limits).every(([key,limit])=>differences[key]<=limit));
    console.log(JSON.stringify({rollingCoefficient,accepted:runs.map(r=>r.accepted),distance:coarse.liftoffDistanceM,differences,refined}));
    return {rollingCoefficient,runs,differences,refined};
  });
  const dryReference = winner.cases.find(row=>row.wind===0);
  const nominal = cases[1].runs[0];
  const matchesPrevious = nominal.liftoffDistanceM===dryReference.liftoffDistanceM && nominal.liftoffTimeS===dryReference.liftoffS;
  const passed = matchesPrevious && cases.every(row=>row.refined);
  const sources = [...Object.keys(ranking.sourceSha256),rankingPath,
    'scripts/stage-trainer-research.mjs','scripts/verify-trainer-runway.mjs'];
  const report = {schemaVersion:1,trainer:winner.id,
    scope:'Calm takeoff on a level runway. Only the assumed rolling coefficient changes.',
    measuredValidation:false,matchesPrevious,passed,limits,cases,
    aerodynamicDataSha256:winner.coefficientsSha256,
    sourceSha256:Object.fromEntries(sources.map(f=>[f,fileHash(path.join(repo,f))])),
  };
  writeFileSync(output,JSON.stringify(report,null,2)+'\n');
  assert.ok(passed,'Runway sensitivity verification failed.');
});
