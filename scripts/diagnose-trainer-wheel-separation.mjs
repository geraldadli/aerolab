import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const referencePath = 'docs/trainer-installation-verification.json';
const wingPath = 'simulation/data/trainer-ground-effect-v1.json';
const tablePath = 'simulation/data/trainer-installation-v1.json';
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch'];
const [directory,output=path.join(repo,'docs/trainer-wheel-separation-diagnosis.json')] = process.argv.slice(2);
if (!directory) throw new Error('Provide the archived trainer span-search directory.');

const reference = read(path.join(repo,referencePath));
for (const [relative,digest] of Object.entries(reference.sourceSha256)) {
  assert.equal(fileHash(path.join(repo,relative)),digest,'Stale installation reference: '+relative);
}
const {files} = trainerResearchInputs(directory);
const table = read(path.join(repo,tablePath));
const wing = read(path.join(repo,wingPath));
const cases = await withTrainerRuntime('trainer-wheel-separation-',patches,async runtime=>{
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const {createTrainer3D} = await fly('trainer-3d');
  const {createCalibratedGround} = await fly('calibrated-ground');
  const {createCalmTakeoff,runCalmTakeoff} = await fly('calm-takeoff');
  const {calibratedAirLoads} = await fly('calibrated-air');
  const {bodyToWorld,eulerFromQuaternion} = await fly('rigid-body');
  const {wheelContactLoads} = await fly('wheel-contact');
  const {propulsionLoads} = await fly('trainer-propulsion');
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const weightN = bench.body.massKg*bench.gravityMs2;
  const options = {groundEffectTable:wing,installationTable:table};

  return reference.cases.filter(c=>c.runs[0].reason==='Uncommanded liftoff before rotation.').map(referenceCase=>{
    const referenceRun = referenceCase.runs[0];
    const powerLimitW = referenceRun.powerLimitW;
    const tailGroundEffect = referenceCase.id!=='propwash';
    const active = createCalmTakeoff(bench,{...options,powerLimitW,installationOptions:{tailGroundEffect,propwash:true}});
    const washOff = createCalmTakeoff(bench,{...options,powerLimitW,installationOptions:{tailGroundEffect,propwash:false}});
    const wingOnly = {...active.environment,installation:null};
    const freeAir = {...wingOnly,groundEffect:null};
    assert.equal(active.controller.rotationSpeedMs,11);

    // Both contact resolutions use the same unaltered controller. Save the
    // loaded approach as well as the rejected state, which is omitted from trace.
    const runs = referenceCase.runs.map(archived=>{
      const {maxSubstepS} = archived.integration;
      const run = runCalmTakeoff(active,{maxSubstepS,maxTimeS:archived.terminal.timeS+.025});
      assert.equal(run.reason,archived.reason);
      assert.equal(run.rotation,null);
      assert.deepEqual(run.state,archived.terminal);
      const release = run.events.filter(event=>event.type==='separation').slice(-3);
      const samples = [...run.trace.slice(-6),{timeS:run.state.timeS,state:run.state,actuators:run.actuators}];
      const loadHistory = samples.map(({state,actuators})=>{
        const lift = env=>calibratedAirLoads(bench.air,state,env,actuators);
        const noGround = lift(freeAir), groundOnly = lift(wingOnly);
        const noWash = lift(washOff.environment), full = lift(active.environment);
        const prop = propulsionLoads(active.propulsion,state,active.environment,actuators.throttle);
        const contact = wheelContactLoads(bench.gearProfile.gear,state);
        const upward = load=>-bodyToWorld(state.orientationBodyToWorld,load.forceBodyN)[2];
        const pitch = load=>load.momentBodyNm[1];
        const balance = {
          freeAirN:upward(noGround),
          wingGroundEffectN:upward(groundOnly)-upward(noGround),
          tailCorrectionN:upward(noWash)-upward(groundOnly),
          propwashN:upward(full)-upward(noWash),
          propellerThrustUpN:upward(prop),
          weightN,
        };
        return {timeS:state.timeS,airspeedMs:full.airspeedMs,
          pitchDeg:eulerFromQuaternion(state.orientationBodyToWorld)[1]*180/Math.PI,
          verticalSpeedUpMs:-state.velocityWorldMs[2],
          pitchRateRadS:state.angularVelocityBodyRadS[1],
          controls:actuators,alphaDeg:full.conditions.alphaDeg,propellerAdvanceRatio:prop.axialAirspeedMs/(prop.rpm/60*active.propulsion.diameterM),
          balance, netUpWithoutWheelsN:upward(full)+upward(prop)-weightN,
          netUpWithoutPropwashOrWheelsN:upward(noWash)+upward(prop)-weightN,
          pitchMomentNm:{freeAir:pitch(noGround),wingGroundEffect:pitch(groundOnly)-pitch(noGround),
            tailCorrection:pitch(noWash)-pitch(groundOnly),propwash:pitch(full)-pitch(noWash),propeller:pitch(prop),wheels:pitch(contact)},
          wheels:contact.contacts.map(({id,gapM,normalN})=>({id,gapM,normalN}))};
      });
      const terminal = loadHistory.at(-1);
      assert.ok(Math.abs(terminal.netUpWithoutWheelsN-archived.terminalLoad.netUpWithNoWheelReactionN)<1e-10);
      assert.ok(terminal.wheels.every(wheel=>wheel.gapM>0&&wheel.normalN===0));
      assert.ok(terminal.airspeedMs<active.controller.rotationSpeedMs);
      return {maxSubstepS,reason:run.reason,release,loadHistory};
    });
    return {id:referenceCase.id,powerLimitW,rotationTriggerMs:active.controller.rotationSpeedMs,runs};
  });
});
assert.equal(cases.length,3);
const evidence = {schemaVersion:1,measuredValidation:false,reference:referencePath,referenceSha256:fileHash(path.join(repo,referencePath)),
  interpretation:'Load differences are evaluated at the same state. They are not independent trajectories.',cases};
writeFileSync(output,JSON.stringify(evidence,null,2)+'\n');
for (const {id,runs} of cases) {
  const {airspeedMs,balance,netUpWithoutWheelsN,netUpWithoutPropwashOrWheelsN} = runs[0].loadHistory.at(-1);
  console.log(JSON.stringify({id,airspeedMs,balance,netUpWithoutWheelsN,netUpWithoutPropwashOrWheelsN}));
}
