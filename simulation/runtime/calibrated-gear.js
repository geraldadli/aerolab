// Virtual target tuning. No measured tyre, strut, friction or hardware data.
import {createTrainerWheelContacts,createWheelContacts} from './wheel-contact.js';
import {createState} from './rigid-body.js';
import {lookupTrainerCoefficients} from './trainer-3d.js';
import {finite,freeze} from './ground-math.js';
export const CALIBRATED_GEAR_VERSION='trainer-gear-targets-1';
const known=new WeakSet();
export function createCalibratedGear(trainer,options={}){
  lookupTrainerCoefficients(trainer,{reynolds:350000,alphaDeg:0,elevatorDeg:0,betaDeg:0,aileronDeg:0,rudderDeg:0,pHat:0,qHat:0,rHat:0});
  if(trainer.body.massKg!==2.2||trainer.data.model.massProperties.cgBodyM.some((v,i)=>Math.abs(v-[-.1315,0,-.00525][i])>1e-10))throw new TypeError('Gear geometry requires the fixed empty trainer mass/CG.');
  const targets={staticSagM:.004,heaveDampingRatio:.65,rollingCoefficient:.035,lateralCoefficient:.6,...options};
  const ranges={staticSagM:[.002,.008],heaveDampingRatio:[.2,1.2],rollingCoefficient:[.005,.15],lateralCoefficient:[.1,1]};
  for(const key of Object.keys(targets)){
    if(!ranges[key])throw new TypeError(`Unknown gear target ${key}.`);
    const v=targets[key],[lo,hi]=ranges[key];if(!Number.isFinite(v)||v<lo||v>hi)throw new RangeError(`Invalid gear target ${key}.`);
  }
  const baseline=createTrainerWheelContacts(),mass=trainer.body.massKg,g=9.80665;
  const rear=baseline.wheels[0].offsetBodyM[0],front=baseline.wheels[2].offsetBodyM[0];
  const noseShare=-rear/(front-rear),shares=[(1-noseShare)/2,(1-noseShare)/2,noseShare];
  const wheels=baseline.wheels.map((w,i)=>{
    const supportedMass=mass*shares[i],spring=supportedMass*g/targets.staticSagM;
    return {...w,springNPerM:spring,damperNsPerM:2*targets.heaveDampingRatio*Math.sqrt(spring*supportedMass),
      rollingCoefficient:targets.rollingCoefficient,lateralCoefficient:targets.lateralCoefficient};
  });
  const result=freeze({version:CALIBRATED_GEAR_VERSION,targets,loadShares:shares,massKg:mass,
    heaveNaturalFrequencyRadS:Math.sqrt(g/targets.staticSagM),
    gear:createWheelContacts({wheels,guards:baseline.guards,evidence:'Virtual targets: static sag and linear heave damping ratio; friction remains assumed. No measured calibration.'}),
    evidence:'Assumed engineering targets, not measured aircraft properties.'});
  known.add(result);return result;
}
export function parkedTrainerState(profile,runwayDownM=0){
  if(!known.has(profile))throw new TypeError('Use createCalibratedGear.');finite(runwayDownM,'Runway datum');
  return createState({timeS:0,positionWorldM:[0,0,runwayDownM-.18+profile.targets.staticSagM],velocityWorldMs:[0,0,0],
    orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0]});
}
