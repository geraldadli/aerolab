import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const reportPath = 'docs/trainer-tail-swirl-verification.json';
const installationPath = 'simulation/data/trainer-installation-v1.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch'];
const sectionPaths = {
  swirlPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailSwirlPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};

function instrument(runtime) {
  const file = path.join(runtime,'trainer-installation.js');
  const original = readFileSync(file,'utf8');
  const line = 'detail.strips.push({spanM,upN,pitchNm,yawNm,crossflowMs:Math.hypot(spin[1],spin[2]),';
  const extra = 'pointM,areaM2,chordM,spin,local,velocity,wingShiftM,incidenceDeg:incidenceDeg+deflection,sideN:change.force[1],';
  assert.equal(original.split(line).length,2,'Tail diagnostic insertion point changed.');
  writeFileSync(file,original.replace(line,line+'\n              '+extra));
}

function archiveRows(report) {
  return report.cases.flatMap(({id,variations})=>variations.flatMap(({fraction,runs})=>runs.flatMap(run=>
    run.atGroundRoll.map(({targetSpeedMs,loads:{after}})=>{
      const fin = after.tail.verticalTail;
      assert.ok(fin.strips.length>0 && fin.strips.every(strip=>!strip.outsideTable));
      return {id,fraction,contactStepS:run.integration.maxSubstepS,targetSpeedMs,airspeedMs:after.airspeedMs,
        peakTangentialMs:Math.max(...fin.strips.map(strip=>strip.crossflowMs)),
        finSideForceN:fin.sideN,finYawNm:fin.yawNm};
    }))));
}

async function probe(runtime,files,archived) {
  instrument(runtime);
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff,runCalmTakeoff},
    {calibratedAirLoads},{propulsionLoads},{tailSwirlSectionChange},{add,cross,scale}] =
    await Promise.all(['trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion',
      'trainer-tail-swirl','ground-math'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const table = {...read(path.join(repo,installationPath)),
    ...Object.fromEntries(Object.entries(sectionPaths).map(([name,file])=>[name,read(path.join(repo,file))]))};
  const groundEffectTable = read(path.join(repo,'simulation/data/trainer-ground-effect-v1.json'));
  const make = swirlTorqueFraction=>createCalmTakeoff(bench,{groundEffectTable,installationTable:table,powerLimitW:450,
    installationOptions:{tailGroundEffect:true,propwash:true,wakeRedirection:'both',wingSwirl:'section',tailSwirl:true,swirlTorqueFraction}});
  const reduced = make(.54), full = make(1);
  assert.equal(reduced.controller.rotationSpeedMs,11);
  assert.deepEqual(reduced.controller,full.controller);
  const run = runCalmTakeoff(reduced,{maxSubstepS:archived.integration.maxSubstepS,maxTimeS:1.52});
  assert.equal(run.rotation,null);
  const fin = table.surfaces.verticalTail;
  const propellerRadiusM = reduced.propulsion.diameterM/2;
  const [nearest,farthest] = [Math.min,Math.max].map(extreme=>extreme(...fin.stations.map(({pointM})=>
    (reduced.propulsion.offsetBodyM[0]-pointM[0])/reduced.propulsion.diameterM)));
  const snapshots = archived.atGroundRoll.map(({targetSpeedMs,loads:{after}})=>{
    const sample = run.trace.find(row=>row.airspeedMs>=targetSpeedMs && row.phase==='accelerate');
    assert.ok(sample);
    assert.ok(Math.abs(sample.airspeedMs-after.airspeedMs)<1e-9);
    assert.ok(Math.abs(sample.air.installation.tailSwirl.verticalTail.yawNm-after.tail.verticalTail.yawNm)<1e-9);
    return {targetSpeedMs,timeS:sample.timeS,airspeedMs:sample.airspeedMs,
      reduced:inspect(reduced,sample),fullAtSameState:inspect(full,sample)};
  });
  return {rotationTriggerMs:11,finStationRangeDiameters:[nearest,farthest],finAreaM2:fin.areaM2,snapshots};

  function inspect(model,{state,actuators}) {
    const env = model.environment;
    const air = calibratedAirLoads(bench.air,state,env,actuators);
    const prop = propulsionLoads(model.propulsion,state,env,actuators.throttle);
    const tail = air.installation.tailSwirl, detail = tail.verticalTail;
    const strips = detail.strips;
    assert.ok(strips.length && strips.every(s=>!s.outsideTable));
    const areaM2 = strips.reduce((sum,s)=>sum+s.areaM2,0);
    const mean = key=>strips.reduce((sum,s)=>sum+key(s)*s.areaM2,0)/areaM2;
    const peakSidewaysSwirlMs = Math.max(...strips.map(s=>Math.abs(s.spin[1])));
    const peakTangentialMs = Math.max(...strips.map(s=>s.crossflowMs));
    const tipSpeedMs = prop.rpm/60*2*Math.PI*propellerRadiusM;
    const sensitivity = [0,.25,.5,.75,1].map(retainedSpeedFraction=>({
      retainedSpeedFraction,...replay(retainedSpeedFraction,true)}));
    const noAxialSpeedup = replay(1,false);
    assert.deepEqual(sensitivity[0],{retainedSpeedFraction:0,sideForceN:0,yawNm:0});
    assert.ok(Math.abs(sensitivity.at(-1).sideForceN-detail.sideN)<1e-9);
    assert.ok(Math.abs(sensitivity.at(-1).yawNm-detail.yawNm)<1e-9);
    assert.ok(Math.abs(detail.yawNm-strips.reduce((sum,s)=>sum+s.pointM[0]*s.sideN,0))<1e-9);
    assert.ok(Math.abs(noAxialSpeedup.yawNm)<Math.abs(detail.yawNm));
    return {rpm:prop.rpm,advanceRatio:prop.axialAirspeedMs/(prop.rpm/60*model.propulsion.diameterM),
      tipSpeedMs,shaftTorqueNm:prop.shaftTorqueNm,carriedTorqueNm:tail.transferredTorqueNm,
      swirlPowerW:tail.swirlPowerW,availablePowerW:tail.availablePowerW,
      stripsImmersed:strips.length,immersedAreaFraction:areaM2/fin.areaM2,
      meanSignedSidewaysSwirlMs:mean(s=>s.spin[1]),peakSidewaysSwirlMs,peakTangentialMs,
      peakTangentialOverTipSpeed:peakTangentialMs/tipSpeedMs,meanAxialIncreaseMs:mean(s=>s.velocity[0]),
      meanLocalAheadSpeedMs:mean(s=>s.local[0]+s.velocity[0]),
      effectiveLeverArmM:Math.abs(detail.yawNm/detail.sideN),sideForceN:detail.sideN,yawNm:detail.yawNm,
      sensitivity,noAxialSpeedup};

    function replay(strength,boost) {
      let sideForceN=0,yawNm=0;
      for (const strip of strips) {
        const {pointM,areaM2,chordM,incidenceDeg,local,velocity,spin} = strip;
        const change = tailSwirlSectionChange({table:table.tailSwirlPolar,surface:fin,
          axialOnly:boost?add(local,velocity):local,spin:scale(spin,strength),areaM2,chordM,incidenceDeg,
          rho:env.densityKgM3,viscosity:env.dynamicViscosityPaS,vertical:true,factors:[1,1]});
        sideForceN += change.force[1];
        yawNm += cross(pointM,change.force)[2];
      }
      return {sideForceN,yawNm};
    }
  }
}

const [directory,output=path.join(repo,'docs/trainer-fin-swirl-audit.json')] = process.argv.slice(2);
if (!directory) throw new Error('Provide the archived trainer span-search directory.');
const report = read(path.join(repo,reportPath));
assert.deepEqual(report.rotorSpinFractions,[.54,1]);
assert.equal(report.problem4Closed,false);
for (const [file,digest] of Object.entries(report.sourceSha256)) {
  assert.equal(fileHash(path.join(repo,file)),digest,'Stale tail-swirl report: '+file);
}
const {files} = trainerResearchInputs(directory);
const archived = report.cases.find(row=>row.id==='combined').variations.find(v=>v.fraction===.54).runs[0];
const replay = await withTrainerRuntime('fin-swirl-audit-',patches,runtime=>probe(runtime,files,archived));
const archive = archiveRows(report);
assert.equal(archive.length,36);
assert.deepEqual(replay.snapshots.map(row=>row.targetSpeedMs),[3,5,7]);
const pointers = [reportPath,installationPath,...Object.values(sectionPaths),'scripts/audit-trainer-fin-swirl.mjs',
  'scripts/stage-trainer-research.mjs','simulation/data/trainer-ground-effect-v1.json',
  ...patches.map(file=>'simulation/'+file),...['trainer-installation.js','trainer-tail-swirl.js',
    'trainer-propwash-swirl.js','trainer-propwash-profile.js','trainer-wake-redirection.js'].map(file=>'simulation/runtime/'+file)];
const evidence = {schemaVersion:1,problem4Closed:false,trainerValidated:false,
  comparisonSource:'https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=16',
  replay,archive,sourceSha256:Object.fromEntries(pointers.map(file=>[file,fileHash(path.join(repo,file))]))};
writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
console.log('Matched three ground-roll samples and summarized '+archive.length+' archived samples.');
