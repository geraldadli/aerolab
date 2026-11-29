import assert from 'node:assert/strict';
import {writeFileSync} from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {basePatches,fileHash,read,repo,trainerResearchInputs,withTrainerRuntime} from './stage-trainer-research.mjs';

const inputs = {
  groundEffect:'simulation/data/trainer-ground-effect-v1.json',
  installation:'simulation/data/trainer-installation-v1.json',
  wingPolar:'simulation/data/trainer-swirl-polar-v1.json',
  tailPolar:'simulation/data/trainer-tail-swirl-polar-v1.json',
};
const patches = [...basePatches,'trainer-ground-effect.runtime.patch','trainer-installation.runtime.patch',
  'trainer-low-advance-wake.runtime.patch','trainer-wake-redirection.runtime.patch','trainer-wing-swirl.runtime.patch',
  'trainer-tail-swirl.runtime.patch','trainer-fin-swirl-transport.runtime.patch'];
const refPath = 'docs/trainer-ground-elevator-verification.json';
const [directory,output=path.join(repo,'docs/trainer-ground-support-at-rotation.json')] = process.argv.slice(2);
if(!directory)throw new Error('Provide the archived trainer span-search directory.');
const readRepo = file=>read(path.join(repo,file));
const ref = readRepo(refPath);
for(const [file,digest] of Object.entries(ref.sourceSha256)){
  assert.equal(fileHash(path.join(repo,file)),digest,'Stale ground elevator evidence: '+file);
}
assert.equal(ref.rotationTriggerMs,11);
assert.equal(ref.problem4Closed,false);
const {files} = trainerResearchInputs(directory);

const grid = {pitchDeg:Array.from({length:11},(_,i)=>(i-5)/10),
  elevatorDeg:Array.from({length:21},(_,i)=>(i-10)/4),extraCompressionM:[0,.001,.002,.003,.004,.005,.006]};
const cases = await withTrainerRuntime('trainer-ground-support-',patches,async runtime=>{
  const fly = name=>import(pathToFileURL(path.join(runtime,name+'.js')).href);
  const [{createTrainer3D},{createCalibratedGround},{createCalmTakeoff},{calibratedAirLoads},{propulsionLoads},
    {bodyToWorld,quaternionFromEuler},{wheelContactLoads}] = await Promise.all([
      'trainer-3d','calibrated-ground','calm-takeoff','calibrated-air','trainer-propulsion','rigid-body','wheel-contact'].map(fly));
  const bench = createCalibratedGround(createTrainer3D(read(files[0])),read(files[1]));
  const gear = bench.gearProfile.gear;
  const weightN = bench.body.massKg*bench.gravityMs2;
  const installationTable = {...readRepo(inputs.installation),swirlPolar:readRepo(inputs.wingPolar),tailSwirlPolar:readRepo(inputs.tailPolar)};
  const options = {groundEffectTable:readRepo(inputs.groundEffect),installationTable};
  return ref.cases.map(({id,powerLimitW})=>({id,powerLimitW,wakeModels:['advancing','static'].map(mode=>{
    const model = createCalmTakeoff(bench,{...options,powerLimitW,installationOptions:{
      tailGroundEffect:id!=='propwash',propwash:true,wakeRedirection:'both',wingSwirl:'section',swirlTorqueFraction:.54,
      tailSwirl:true,finSwirlTransport:mode}});
    assert.equal(model.controller.rotationSpeedMs,11);
    const {environment,propulsion} = model;
    let minimum=null, maximum=null, count=0, countsWithDownwardBalance=0;
    const verticalBalance = [];
    for(const pitchDeg of grid.pitchDeg){
      const orientationBodyToWorld = quaternionFromEuler(0,pitchDeg*Math.PI/180,0);
      const q=orientationBodyToWorld;
      const firstContactDownM = Math.max(...gear.wheels.map(w=>-bodyToWorld(q,w.offsetBodyM)[2]));
      for(const elevatorDeg of grid.elevatorDeg){
        let prior=null;
        for(const extraCompressionM of grid.extraCompressionM){
          const row=forces(elevatorDeg,extraCompressionM);
          minimum=minimum===null||row.upwardResidualN<minimum.upwardResidualN?row:minimum;
          maximum=maximum===null||row.upwardResidualN>maximum.upwardResidualN?row:maximum;
          count++;
          if(row.upwardResidualN<=0)countsWithDownwardBalance++;
          if(prior&&prior.upwardResidualN<=0&&row.upwardResidualN>0){
            let lower=prior.extraCompressionM, upper=extraCompressionM;
            for(let i=0;i<25;i++){
              const mid=(lower+upper)/2;
              if(forces(elevatorDeg,mid).upwardResidualN>0)upper=mid;
              else lower=mid;
            }
            const balanced=forces(elevatorDeg,(lower+upper)/2);
            assert.ok(Math.abs(balanced.upwardResidualN)<1e-6);
            verticalBalance.push(balanced);
          }
          prior=row;
        }
      }

      function forces(elevatorDeg,extraCompressionM){
        const state={timeS:0,positionWorldM:[0,0,firstContactDownM+extraCompressionM],velocityWorldMs:[11,0,0],
          orientationBodyToWorld,angularVelocityBodyRadS:[0,0,0]};
        const wheels=wheelContactLoads(gear,state);
        if(extraCompressionM>0)assert.ok(wheels.contacts.every(w=>w.normalN>0));
        const prop=propulsionLoads(propulsion,state,environment,1);
        const up=load=>-bodyToWorld(q,load.forceBodyN)[2];
        const air=calibratedAirLoads(bench.air,state,environment,{elevatorDeg,rudderDeg:0,aileronDeg:0,throttle:1});
        return {pitchDeg,elevatorDeg,extraCompressionM,
          upwardResidualN:up(air)+up(prop)-wheels.forceWorldN[2]-weightN,
          netPitchMomentNm:air.momentBodyNm[1]+prop.momentBodyNm[1]+wheels.momentBodyNm[1],
          airUpN:up(air),thrustUpN:up(prop),wheelSupportN:-wheels.forceWorldN[2],
          wheelLoadsN:wheels.contacts.map(w=>w.normalN)};
      }
    }
    return {mode,weightN,count,countsWithDownwardBalance,minimum,maximum,verticalBalance};
  })}));
});
const filesToHash = [refPath,'scripts/check-trainer-ground-support.mjs','scripts/stage-trainer-research.mjs',
  ...Object.values(inputs),...patches.map(p=>'simulation/'+p),...['calm-takeoff','wheel-contact','calibrated-air',
    'calibrated-ground','trainer-propulsion','rigid-body','trainer-ground-effect','trainer-installation',
    'trainer-fin-swirl-transport'].map(f=>'simulation/runtime/'+f+'.js')];
writeFileSync(output,JSON.stringify({schemaVersion:1,problem4Closed:false,trainerValidated:false,
  scope:'Fixed speed and full ground-roll throttle with zero bank, yaw, lateral controls and angular rates. The compression grid starts at all tires geometrically touching and adds up to 6 mm. Rows are force snapshots, not integrated trajectories.',
  rotationTriggerMs:11,grid,cases,sourceSha256:Object.fromEntries(filesToHash.map(file=>[file,fileHash(path.join(repo,file))]))},null,2)+'\n');
console.log(JSON.stringify(cases.map(({id,wakeModels})=>[id,wakeModels.map(m=>[m.mode,m.verticalBalance.length,
  Math.min(...m.verticalBalance.map(row=>row.netPitchMomentNm))])])));
