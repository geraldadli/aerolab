import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {isMainThread,parentPort,Worker,workerData} from 'node:worker_threads';
import {basePatches,fileHash,hash,rankingPath,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const sourcePatches = [...basePatches,'trainer-gust.runtime.patch'];
const resolutions = [{maxSubstepS:.0005,airStepS:.0025},{maxSubstepS:.00025,airStepS:.00125}];
const limits = {liftoffTimeS:.02,clearanceTimeS:.02,clearanceDistanceM:.05,terminalPositionM:.02,terminalRateRadS:.002};
const observationEndS = 15;

function pulse(startS,durationS,peakWorldMs) {
  return {startS,durationS,peakWorldMs};
}

const scenarios = [
  {id:'ground-from-right',phase:'accelerate',gustWind:pulse(.7,1.2,[0,-.1,0])},
  {id:'ground-from-left',phase:'accelerate',gustWind:pulse(.7,1.2,[0,.1,0])},
  {id:'rotation-headwind',phase:'rotate',gustWind:pulse(1.3,1.4,[-.2,0,0])},
  {id:'climb-from-right',phase:'climb',gustWind:pulse(6.4,1.2,[0,-.18,0])},
  {id:'climb-from-left',phase:'climb',gustWind:pulse(6.4,1.2,[0,.18,0])},
  {id:'climb-updraft',phase:'climb',gustWind:pulse(6.4,1.2,[0,0,-.18])},
  {id:'climb-downdraft',phase:'climb',gustWind:pulse(6.4,1.2,[0,0,.18])},
];
const rejected = {id:'unsupported-updraft',gustWind:pulse(6.4,1.2,[0,0,-12])};

const vectorDiff = (a,b) => Math.max(...a.map((value,i)=>Math.abs(value-b[i])));
const eventTime = event => event?.timeBracketS[1] ?? null;
const eventDistance = event => event?.positionWorldM[0] ?? null;

async function runBatch({runtime,files,cases}) {
  const fly = name => import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmClimb,runCalmClimb} = await fly('calm-climb');
  const {runCalmTakeoff} = await fly('calm-takeoff');
  const {airRelativeVelocityBody} = await fly('rigid-body');
  const {assessFlightSite,createFlightSite} = await fly('flight-site');
  const {ACTUATOR_LIMITS} = await fly('flight-actuators');
  const {PATH_RECOVERY_GATES} = await fly('path-recovery');
  const model = createCalmClimb(createCalibratedGround(createTrainer3D(read(files[0])),read(files[1])),
    {stabilizeClimbLimit:true});
  const site = createFlightSite();

  function checkTrace(run,gustWind,steadyWind) {
    const errors = new Set();
    for (const [index,row] of run.trace.entries()) {
      const previous = run.trace[index-1];
      const dt = previous ? row.timeS-previous.timeS : 0;
      if (row.timeS!==row.state.timeS || previous && !(dt>0 && dt<=.01000001)) errors.add('Trace time is inconsistent.');
      const base = [0,steadyWind,0];
      const fraction = gustWind ? (row.timeS-gustWind.startS)/gustWind.durationS : 0;
      const gain = fraction>0 && fraction<1 ? Math.sin(Math.PI*fraction)**2 : 0;
      const expected = gustWind ? base.map((v,i)=>v+gain*gustWind.peakWorldMs[i]) : base;
      const wind = gustWind ? row.windWorldMs : base;
      if (!wind || vectorDiff(wind,expected)>5e-14) {
        errors.add('Recorded wind disagrees with the independent gust formula.');
        continue;
      }
      const relative = airRelativeVelocityBody(row.state,wind);
      const [,q,r] = row.state.angularVelocityBodyRadS;
      const [,y,z] = model.takeoff.propulsion.offsetBodyM;
      const axialAtPropeller = Math.max(0,relative[0]+q*z-r*y);
      if (Math.abs(row.airspeedMs-Math.hypot(...relative))>1e-12 ||
          Math.abs(row.propulsion.axialAirspeedMs-axialAtPropeller)>1e-12) {
        errors.add('Airspeed or propeller inflow disagrees with the recorded wind.');
      }
      for (const [axis,limit] of Object.entries(ACTUATOR_LIMITS)) {
        const value = row.actuators[axis];
        if (!Number.isFinite(value) || value<limit.min || value>limit.max ||
            previous && Math.abs(value-previous.actuators[axis])>limit.rate*dt+1e-8) errors.add('Control position or rate exceeded.');
      }
      if (Object.values(row.actuatorStatus?.saturated??{}).some(Boolean)) errors.add('Control request saturated.');
      if (row.phase!=='accelerate' && row.air.calibrationWeight!==1) errors.add('Airflow left full calibration.');
      if (row.contacts?.some(w=>w.normalN<0||w.frictionPowerW>1e-10)) errors.add('Wheel load or friction was inconsistent.');
    }
    return [...errors];
  }

  function summarize(run,gustWind,steadyWind) {
    const flightSite = assessFlightSite(run.envelope,site,run.trace,{sourceRunOk:run.ok});
    const errors = checkTrace(run,gustWind,steadyWind);
    const terminal = run.trace.at(-1).state;
    const postGust = gustWind ? run.trace.filter(row=>row.timeS>=gustWind.startS+gustWind.durationS-1e-8) : [];
    const endS = gustWind ? gustWind.startS+gustWind.durationS : null;
    const lastOutside = postGust.findLastIndex(row=>Math.abs(row.state.positionWorldM[1])>PATH_RECOVERY_GATES.crossTrackM ||
      Math.abs(row.state.velocityWorldMs[1])>PATH_RECOVERY_GATES.lateralVelocityMs);
    const settled = postGust[lastOutside+1];
    const settleAfterGustS = settled ? Math.max(0,settled.timeS-endS) : null;
    const holdS = settled ? terminal.timeS-settled.timeS : null;
    const pathRecovered = !gustWind || (settleAfterGustS!==null && settleAfterGustS<=PATH_RECOVERY_GATES.settleDeadlineS &&
      holdS>=PATH_RECOVERY_GATES.minimumHoldS-1e-8);
    const active = gustWind ? run.trace.filter(row=>row.timeS>gustWind.startS && row.timeS<endS) : [];
    const activePhases = [...new Set(active.map(row=>row.phase))];
    return {
      accepted:run.ok && run.fullyCalibrated && flightSite.ok && !errors.length && pathRecovered &&
        terminal.timeS>=observationEndS-1e-8,
      completed:run.ok, fullyCalibrated:run.fullyCalibrated, reason:run.reason, errors, pathRecovered,
      liftoffTimeS:eventTime(run.baseline.liftoff),liftoffDistanceM:eventDistance(run.baseline.liftoff),
      clearanceTimeS:eventTime(run.clearanceEvent),clearanceDistanceM:eventDistance(run.clearanceEvent),
      peakCrossTrackM:Math.max(...run.trace.map(row=>Math.abs(row.state.positionWorldM[1]))),
      peakBankDeg:Math.max(...run.trace.map(row=>Math.abs(row.bankDeg))),
      terminal, energyWh:run.energyWh, settleAfterGustS, activePhases,
      site:{status:flightSite.status,minimumLateralMarginM:flightSite.minimumLateralMarginM,failure:flightSite.failure},
      traceSha256:hash(JSON.stringify(run.trace)),
      flightStateSha256:hash(JSON.stringify(run.trace.map(({windWorldMs,...row})=>row))),
    };
  }

  const results = [];
  for (const entry of cases) {
    const level = entry.refine ? resolutions : [resolutions[0]];
    const runs = level.map(integration=>{
      const {gustWind,takeoffCrosswindMs=0} = entry;
      const run = runCalmClimb(model,{observationEndS,takeoffCrosswindMs,...integration,...(gustWind ? {gustWind} : {})});
      return {integration,...summarize(run,gustWind,takeoffCrosswindMs)};
    });
    results.push({...entry,runs});
    console.log(entry.id+': '+runs.map(run=>run.completed?'complete':run.reason).join(', '));
  }
  const stageProbe = cases.some(entry=>entry.id==='zero-gust') ? checkSubstepWind() : null;
  return {results,stageProbe};

  function checkSubstepWind() {
    const settings = {maxTimeS:.03};
    const still = runCalmTakeoff(model.takeoff,settings);
    const pulsed = runCalmTakeoff(model.takeoff,{...settings,gustWind:pulse(.012,.004,[-.1,0,0])});
    const onlyBetweenTicks = pulsed.trace.every(row=>row.windWorldMs.every(value=>value===0));
    const complete = still.trace.length===4 && pulsed.trace.length===4;
    const differenceMs = vectorDiff(still.state.velocityWorldMs,pulsed.state.velocityWorldMs);
    return {onlyBetweenTicks,differenceMs,passed:complete && onlyBetweenTicks && differenceMs>1e-9};
  }
}

function compare([coarse,fine]) {
  const diff = (a,b) => a===null || b===null ? null : Math.abs(a-b);
  const differences = {
    liftoffTimeS:diff(coarse.liftoffTimeS,fine.liftoffTimeS),
    clearanceTimeS:diff(coarse.clearanceTimeS,fine.clearanceTimeS),
    clearanceDistanceM:diff(coarse.clearanceDistanceM,fine.clearanceDistanceM),
    terminalPositionM:vectorDiff(coarse.terminal.positionWorldM,fine.terminal.positionWorldM),
    terminalRateRadS:vectorDiff(coarse.terminal.angularVelocityBodyRadS,fine.terminal.angularVelocityBodyRadS),
  };
  return {...differences,passed:coarse.accepted && fine.accepted &&
    Object.entries(limits).every(([key,limit])=>Number.isFinite(differences[key]) && differences[key]<=limit)};
}

async function main() {
  const [directory,output=path.join(repo,'docs/trainer-gust-verification.json')] = process.argv.slice(2);
  if (!directory) throw new Error('Usage: node scripts/verify-trainer-gusts.mjs <candidate-data-directory> [report.json]');
  const {ranking:ranks,winner,files} = trainerResearchInputs(directory);
  return withTrainerRuntime('aerolab-gust-',sourcePatches,async runtime=>{
    const controls = winner.cases.map(row=>({id:'steady-'+row.wind,takeoffCrosswindMs:row.wind}));
    const zero = {id:'zero-gust',gustWind:pulse(1.3,1.4,[0,0,0])};
    const queue = [...scenarios.map(entry=>({...entry,refine:true})),...controls,zero,rejected];
    const workerCount = 6;
    const batches = Array.from({length:workerCount},(_,index)=>queue.filter((_,i)=>i%workerCount===index));
    const workers = batches.map(cases=>new Worker(new URL(import.meta.url),{workerData:{runtime,files,cases}}));
    let all;
    try {
      all = await Promise.all(workers.map(worker=>new Promise((resolve,reject)=>{
        worker.once('message',resolve);
        worker.once('error',reject);
        worker.once('exit',code=>{if(code!==0)reject(new Error('Gust worker exited with '+code));});
      })));
    } finally {
      await Promise.all(workers.map(worker=>worker.terminate()));
    }
    const byId = new Map(all.flatMap(batch=>batch.results).map(row=>[row.id,row]));
    const stageProbe = all.find(batch=>batch.stageProbe).stageProbe;
    const cases = scenarios.map(({id})=>{
      const row = byId.get(id);
      return {...row,refinement:compare(row.runs)};
    });
    const baselines = controls.map(({id,takeoffCrosswindMs})=>{
      const a = byId.get(id).runs[0];
      const b = winner.cases.find(row=>row.wind===takeoffCrosswindMs);
      const matchesPrevious = a.accepted && a.clearanceDistanceM===b.distanceTo15mM &&
        a.liftoffDistanceM===b.liftoffDistanceM && a.liftoffTimeS===b.liftoffS;
      return {takeoffCrosswindMs,matchesPrevious,run:a};
    });
    const zeroMatches = byId.get(zero.id).runs[0].flightStateSha256===baselines.find(b=>b.takeoffCrosswindMs===0).run.flightStateSha256;
    const unsupported = byId.get(rejected.id);
    const rejectsUnsupported = !unsupported.runs[0].completed && !unsupported.runs[0].accepted &&
      /outside|calibrat/i.test(unsupported.runs[0].reason ?? '');
    const passed = baselines.every(b=>b.matchesPrevious) && zeroMatches &&
      stageProbe.passed && cases.every(c=>c.refinement.passed && c.runs.every(r=>r.activePhases.includes(c.phase))) &&
      rejectsUnsupported;
    const baselineCalm = baselines.find(b=>b.takeoffCrosswindMs===0).run;
    const filesUsed = [
      ...Object.keys(ranks.sourceSha256),
      ...sourcePatches.map(file=>'simulation/'+file),
      'simulation/runtime/gust-wind.js','tests/gust-wind.test.mjs','scripts/stage-trainer-research.mjs','scripts/verify-trainer-gusts.mjs',rankingPath,
    ];
    const report = {
      schemaVersion:1,version:'trainer-temporal-cosine-gust-1',trainer:ranks.winner,observationEndS,passed,limits,
      cases,baselines,zeroMatches,stageProbe,unsupported,rejectsUnsupported,measuredValidation:false,
      aerodynamicDataSha256:winner.coefficientsSha256,
      sourceSha256:Object.fromEntries(filesUsed.map(file=>[file,fileHash(path.join(repo,file))])),
    };
    writeFileSync(path.resolve(output),JSON.stringify(report,null,2)+'\n');
    console.log(JSON.stringify({passed,baselineChecks:baselines.map(b=>b.matchesPrevious),zeroMatches,
      stageProbe,rejectsUnsupported,unsupportedReason:unsupported.runs[0].reason,
      cases:cases.map(c=>({id:c.id,accepted:c.runs.map(r=>r.accepted),reason:c.runs.map(r=>r.reason),
        errors:c.runs.map(r=>r.errors),site:c.runs.map(r=>r.site.status),activePhases:c.runs[0].activePhases,
        pathRecovered:c.runs.map(r=>r.pathRecovered),distanceDeltaM:c.runs[0].clearanceDistanceM===null?null:
          c.runs[0].clearanceDistanceM-baselineCalm.clearanceDistanceM,refinement:c.refinement}))},null,2));
    if (!passed) process.exitCode=1;
  });
}

if (isMainThread) await main();
else parentPort.postMessage(await runBatch(workerData));
