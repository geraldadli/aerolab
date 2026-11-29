// Bounded development controller. No change to the public planar simulation.
import {initializeCalibratedGround} from './calibrated-ground.js';
import {calibratedAirLoads} from './calibrated-air.js';
import {createTrainerPropulsion,propulsionLoads} from './trainer-propulsion.js';
import {createActuatorState,actuatorRamp,ACTUATOR_LIMITS,ACTUATOR_VERSION} from './flight-actuators.js';
import {wheelContactLoads,stepWithWheelContacts,WHEEL_CONTACT_VERSION} from './wheel-contact.js';
import {eulerFromQuaternion,airRelativeVelocityBody,RIGID_BODY_VERSION} from './rigid-body.js';
import {add,cross,dot,freeze} from './ground-math.js';
import {steadyClimbEnvironment} from './climb-crosswind.js';
export const TAKEOFF_VERSION='trainer-calm-takeoff-1';
export const CROSSWIND_TAKEOFF_VERSION='trainer-steady-crosswind-takeoff-1';
export const CALM_ENVIRONMENT=freeze({densityKgM3:1.225,dynamicViscosityPaS:1.789e-5,windWorldMs:[0,0,0]});
const rad=Math.PI/180,known=new WeakSet(),clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
export function createCalmTakeoff(bench,options={}){
  for(const key of Object.keys(options))if(key!=='powerLimitW')throw new TypeError(`Unsupported calm-takeoff model option: ${key}.`);
  const {powerLimitW=350}=options;
  initializeCalibratedGround(bench); // Require a validated calibrated bench.
  const model=freeze({version:TAKEOFF_VERSION,bench,propulsion:createTrainerPropulsion(bench.air.trainer,{powerLimitW}),
    controller:{periodS:.01,rotationSpeedMs:11,rotationPitchDeg:5,climbAlphaDeg:3,maxPitchRateRadS:.15,
      pitchRateGain:3,pitchAttitudeGain:2,rollAttitudeGain:4,rollRateGain:3,yawAttitudeGain:2,yawRateGain:2,
      rotationThrottle:.45,airborneThrottle:.40,lateralControlEnableMs:7},
    mission:{cgHeightM:.5,wheelGapM:.1,continuousAirborneS:.25,maxRunwayDistanceM:150},environment:CALM_ENVIRONMENT});
  known.add(model);return model;
}
function requireModel(model){if(!known.has(model))throw new TypeError('Use createCalmTakeoff.');}
function snapshot(model,state,actuators,environment=model.environment){
  const air=calibratedAirLoads(model.bench.air,state,environment,actuators),prop=propulsionLoads(model.propulsion,state,environment,actuators.throttle);
  const wheel=wheelContactLoads(model.bench.gearProfile.gear,state),euler=eulerFromQuaternion(state.orientationBodyToWorld);
  return {air,prop,wheel,euler,speed:Math.hypot(...airRelativeVelocityBody(state,environment.windWorldMs)),
    gamma:Math.atan2(-state.velocityWorldMs[2],Math.hypot(state.velocityWorldMs[0],state.velocityWorldMs[1]))};
}
export function takeoffCommand(model,state,actuators,phase,guidance=null,environment=model.environment){
  requireModel(model);if(!['accelerate','rotate','airborne'].includes(phase))throw new RangeError('Invalid controller phase.');
  if(environment!==model.environment&&phase!=='airborne')throw new RangeError('Environment override is airborne-only.');
  if(guidance!==null&&(phase!=='airborne'||Object.keys(guidance).some(k=>!['pitchTargetDeg','throttle'].includes(k))||!Number.isFinite(guidance.pitchTargetDeg)||!Number.isFinite(guidance.throttle)||guidance.throttle<0||guidance.throttle>1||Math.abs(guidance.pitchTargetDeg)>20))throw new RangeError('Unsupported airborne guidance.');
  return commandForEnvironment(model,state,actuators,phase,guidance,environment);
}
function commandForEnvironment(model,state,actuators,phase,guidance,environment){
  const v=snapshot(model,state,actuators,environment),c=model.controller,[roll,pitch,yaw]=v.euler,w=state.angularVelocityBodyRadS;
  const pitchTarget=guidance?guidance.pitchTargetDeg*rad:phase==='accelerate'?0:phase==='rotate'?c.rotationPitchDeg*rad:v.gamma+c.climbAlphaDeg*rad;
  const desiredQ=clamp(c.pitchAttitudeGain*(pitchTarget-pitch),-c.maxPitchRateRadS,c.maxPitchRateRadS);
  const acceleration=[-c.rollAttitudeGain*roll-c.rollRateGain*w[0],c.pitchRateGain*(desiredQ-w[1]),-c.yawAttitudeGain*yaw-c.yawRateGain*w[2]];
  const I=model.bench.body.inertiaBodyKgM2,momentum=I.map(row=>dot(row,w));
  const target=add(I.map(row=>dot(row,acceleration)),cross(w,momentum)).map((x,i)=>x-v.prop.momentBodyNm[i]);
  // During rotation use actual wheel torque, not a guessed ground pivot inertia.
  if(phase!=='accelerate')target[1]-=v.wheel.momentBodyNm[1];
  const requested={elevatorDeg:0,aileronDeg:0,rudderDeg:0,throttle:phase==='accelerate'?1:phase==='rotate'?c.rotationThrottle:c.airborneThrottle};
  if(guidance)requested.throttle=guidance.throttle;
  const aero=values=>calibratedAirLoads(model.bench.air,state,environment,{...actuators,...values}).momentBodyNm;
  if(phase!=='accelerate'){
    let lo=-12,hi=5;const low=aero({elevatorDeg:lo})[1],high=aero({elevatorDeg:hi})[1];
    if(!(low>high))throw new RangeError('Unsupported elevator moment slope.');
    if(target[1]>=low||target[1]<=high)requested.elevatorDeg=lo+(target[1]-low)*(hi-lo)/(high-low);
    else{for(let i=0;i<18;i++){const mid=(lo+hi)/2;if(aero({elevatorDeg:mid})[1]>target[1])lo=mid;else hi=mid;}requested.elevatorDeg=(lo+hi)/2;}
  }
  if(v.speed>=c.lateralControlEnableMs){
    const elevatorDeg=clamp(requested.elevatorDeg,-12,5);
    const base=aero({elevatorDeg,aileronDeg:0,rudderDeg:0});
    const a=aero({elevatorDeg,aileronDeg:1,rudderDeg:0}).map((x,i)=>x-base[i]);
    const r=aero({elevatorDeg,aileronDeg:0,rudderDeg:1}).map((x,i)=>x-base[i]);
    const det=a[0]*r[2]-r[0]*a[2];if(Math.abs(det)<1e-9)throw new RangeError('Insufficient lateral control authority.');
    const mx=target[0]-base[0],mz=target[2]-base[2];
    requested.aileronDeg=(mx*r[2]-r[0]*mz)/det;requested.rudderDeg=(a[0]*mz-mx*a[2])/det;
  }
  return {requested,pitchTargetDeg:pitchTarget/rad,desiredPitchRateRadS:desiredQ,targetAeroMomentBodyNm:target};
}
// Integrate motor draw exactly for a clipped linear throttle ramp. The power
// ceiling can be crossed within the step, independently of actuator saturation.
export function batteryEnergyIncrementWh(model,initial,requested,dt){
  requireModel(model);const ramp=actuatorRamp(initial,requested,dt),u0=initial.throttle,target=ramp.limited.throttle,rate=ACTUATOR_LIMITS.throttle.rate;
  const delta=target-u0,sign=Math.sign(delta),reach=Math.abs(delta)/rate,cap=model.propulsion.powerLimitW/350;
  const times=[0,dt];if(reach>0&&reach<dt)times.push(reach);
  const crossing=sign?(cap-u0)/(sign*rate):Infinity;if(crossing>0&&crossing<Math.min(dt,reach))times.push(crossing);times.sort((a,b)=>a-b);
  const power=t=>Math.min(model.propulsion.powerLimitW,350*(u0+sign*rate*Math.min(t,reach)))+model.propulsion.avionicsPowerW;
  let joules=0;for(let i=1;i<times.length;i++)joules+=(times[i]-times[i-1])*(power(times[i])+power(times[i-1]))/2;
  return joules/3600;
}
export function runCalmTakeoff(model,options={}){
  requireModel(model);
  for(const key of Object.keys(options))if(!['maxTimeS','maxSubstepS','stopAfter','takeoffCrosswindMs'].includes(key))throw new TypeError(`Unsupported calm-takeoff run option: ${key}.`);
  const {maxTimeS=20,maxSubstepS=.0005,stopAfter='liftoff',takeoffCrosswindMs=0}=options;
  if(!Number.isFinite(takeoffCrosswindMs)||Math.abs(takeoffCrosswindMs)>.1)throw new RangeError('Takeoff crosswind must be in [-0.10, 0.10] m/s.');
  const environment=steadyClimbEnvironment(model.environment,takeoffCrosswindMs);
  const windy=takeoffCrosswindMs!==0;
  if(!Number.isFinite(maxTimeS)||maxTimeS<=0||maxTimeS>30)throw new RangeError('Takeoff time limit must be 0–30 s.');
  if(!Number.isFinite(maxSubstepS)||maxSubstepS<=0||maxSubstepS>.0005)throw new RangeError('Unsupported contact substep.');
  if(!['acceleration','rotation','liftoff'].includes(stopAfter))throw new RangeError('Unsupported takeoff checkpoint.');
  let s=initializeCalibratedGround(model.bench),actuators=createActuatorState(),phase='accelerate',energyWh=0,airborneSince=null;
  let rotation=null,liftoff=null,rotationEstablished=null,reason=null,completed=false,calibratedRotation=true;
  const trace=[],events=[];let partialAirStages=0,peakElectricalPowerW=0,minimumNormalN=Infinity;
  function record(command=null,ramp=null){
    const v=snapshot(model,s,actuators,environment);
    trace.push({timeS:s.timeS,phase,state:s,actuators,command,actuatorStatus:ramp?{limited:ramp.limited,saturated:ramp.saturated,rateLimited:ramp.rateLimited}:null,
      air:{conditions:v.air.conditions,calibrationWeight:v.air.calibrationWeight,regime:v.air.regime},propulsion:v.prop,
      contacts:v.wheel.contacts,pitchDeg:v.euler[1]/rad,bankDeg:v.euler[0]/rad,headingDeg:v.euler[2]/rad,airspeedMs:v.speed,energyWh});
    return v;
  }
  record();
  for(let tick=0;tick<Math.floor(maxTimeS/model.controller.periodS);tick++){
    const dt=model.controller.periodS,startTime=s.timeS;let command,ramp,result,substats={partial:0,power:0};
    try{
      const before=snapshot(model,s,actuators,environment);
      if(phase==='accelerate'&&before.speed>=model.controller.rotationSpeedMs){phase='rotate';rotation={timeS:s.timeS,positionWorldM:[...s.positionWorldM],airspeedMs:before.speed};}
      command=commandForEnvironment(model,s,actuators,phase,null,environment);ramp=actuatorRamp(actuators,command.requested,dt);
      const initialActuators=actuators;
      result=stepWithWheelContacts(model.bench.body,model.bench.gearProfile.gear,s,dt,stage=>{
        const achieved=actuatorRamp(initialActuators,command.requested,Math.max(0,Math.min(dt,stage.timeS-startTime))).achieved;
        const air=calibratedAirLoads(model.bench.air,stage,environment,achieved),prop=propulsionLoads(model.propulsion,stage,environment,achieved.throttle);
        if(phase!=='accelerate'&&air.calibrationWeight!==1)throw new RangeError('Rotation left fully calibrated aerodynamic conditions.');
        if(air.calibrationWeight!==1)substats.partial++;
        substats.power=Math.max(substats.power,prop.electricalPowerW);
        return {forceBodyN:add(air.forceBodyN,prop.forceBodyN),momentBodyNm:add(air.momentBodyNm,prop.momentBodyNm),forceWorldN:[0,0,model.bench.body.massKg*model.bench.gravityMs2]};
      },{maxSubstepS});
      if(windy&&airborneSince!==null&&result.events.some(event=>event.type==='contact')){
        throw new RangeError('Recontact after first all-wheel separation.');
      }
      const increment=batteryEnergyIncrementWh(model,actuators,command.requested,dt);
      if(energyWh+increment>model.propulsion.usableBatteryWh)throw new RangeError('Usable battery energy exhausted.');
      s=result.state;actuators=ramp.achieved;energyWh+=increment;events.push(...result.events);partialAirStages+=substats.partial;peakElectricalPowerW=Math.max(peakElectricalPowerW,substats.power);
      const now=snapshot(model,s,actuators,environment);minimumNormalN=Math.min(minimumNormalN,...now.wheel.contacts.map(c=>c.normalN));
      const clear=now.wheel.contacts.every(c=>c.gapM>0&&c.normalN===0);
      if(clear){
        if(!rotation)throw new RangeError('Uncommanded liftoff before rotation.');
        if(airborneSince===null){airborneSince=s.timeS;liftoff={timeBracketS:[startTime,s.timeS],positionWorldM:[...s.positionWorldM],airspeedMs:now.speed};}
        phase='airborne';
      }else if(airborneSince!==null){throw new RangeError('Recontact after first all-wheel separation.');}
      if(rotation&&!rotationEstablished&&now.euler[1]>.25*rad&&now.wheel.contacts.find(c=>c.id==='nose').gapM>.001&&now.wheel.contacts.some(c=>c.id.startsWith('main')&&c.normalN>0)){rotationEstablished={timeS:s.timeS,positionWorldM:[...s.positionWorldM],pitchDeg:now.euler[1]/rad};}
      if(phase!=='accelerate'&&now.air.calibrationWeight!==1)calibratedRotation=false;
      record(command,ramp);
      if(s.positionWorldM[0]>model.mission.maxRunwayDistanceM)throw new RangeError('Runway distance limit exceeded.');
      if(stopAfter==='acceleration'&&now.speed>=8.5){completed=true;break;}
      if(stopAfter==='rotation'&&rotationEstablished){completed=true;break;}
      if(stopAfter==='liftoff'&&rotationEstablished&&airborneSince!==null&&s.timeS-airborneSince>=model.mission.continuousAirborneS&&-s.positionWorldM[2]>=model.mission.cgHeightM&&now.wheel.contacts.every(c=>c.gapM>=model.mission.wheelGapM)&&s.velocityWorldMs[2]<0){completed=true;break;}
    }catch(error){reason=error.message;break;}
  }
  if(!completed&&!reason)reason='Time limit before requested takeoff checkpoint.';
  return {ok:completed,checkpoint:stopAfter,reason,modelVersion:model.version,state:s,actuators,phase,energyWh,rotation,rotationEstablished,liftoff,
    trace,events,diagnostics:{partialAirStages,calibratedRotation,peakElectricalPowerW,minimumNormalN},
    environment,controller:model.controller,mission:model.mission,propulsionModel:model.propulsion,actuatorLimits:ACTUATOR_LIMITS,
    ...(windy?{crosswindTakeoff:{version:CROSSWIND_TAKEOFF_VERSION,crosswindMs:takeoffCrosswindMs}}:{}),
    integration:{controllerPeriodS:model.controller.periodS,maxSubstepS,rigidBodyVersion:RIGID_BODY_VERSION,contactVersion:WHEEL_CONTACT_VERSION},
    modelSources:{trainer:model.bench.air.trainer.data.provenance,lowRe:model.bench.air.data.provenance,
      calibratedAirVersion:model.bench.air.version,gearProfile:model.bench.gearProfile,actuatorVersion:ACTUATOR_VERSION,
      massKg:model.bench.body.massKg,inertiaBodyKgM2:model.bench.body.inertiaBodyKgM2},measuredValidation:false};
}
