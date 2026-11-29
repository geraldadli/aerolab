// Continue the unchanged first-liftoff run with closed-loop airborne guidance.
import {createCalmTakeoff,runCalmTakeoff,takeoffCommand,batteryEnergyIncrementWh} from './calm-takeoff.js';
import {calibratedAirLoads} from './calibrated-air.js';
import {propulsionLoads} from './trainer-propulsion.js';
import {actuatorRamp} from './flight-actuators.js';
import {stepRigidBody,airRelativeVelocityBody,eulerFromQuaternion} from './rigid-body.js';
import {wheelContactLoads} from './wheel-contact.js';
import {createTrainerEnvelope,aircraftClearance} from './aircraft-clearance.js';
import {add,freeze} from './ground-math.js';
import {createClimbDisturbance,disturbanceMomentBodyNm,disturbanceImpulseBodyNms} from './climb-disturbance.js';
import {refineClimbLateralCommand,LATERAL_ALLOCATION_VERSION} from './lateral-allocation.js';
import {returnToPathCommand,PATH_GUIDANCE,COMPENSATED_PATH_GUIDANCE} from './path-guidance.js';
import {WIND_COMPENSATION,updateWindCompensation} from './wind-compensation.js';
import {steadyClimbEnvironment,CLIMB_CROSSWIND_VERSION} from './climb-crosswind.js';
export const CLIMB_VERSION='trainer-calm-climb-4';
const rad=Math.PI/180,clamp=(x,a,b)=>Math.max(a,Math.min(b,x)),known=new WeakSet();
export function createCalmClimb(bench,options={}){
  const {lateralAllocation='nonlinear',returnToPath=lateralAllocation!=='legacy',steadyWindCompensation=returnToPath,...takeoffOptions}=options;
  if(typeof steadyWindCompensation!=='boolean'||steadyWindCompensation&&!returnToPath)throw new RangeError('Wind compensation requires path guidance and a boolean selection.');
  if(typeof returnToPath!=='boolean'||returnToPath&&lateralAllocation==='legacy')throw new RangeError('Path guidance requires nonlinear allocation and a boolean selection.');
  if(!['legacy','nonlinear'].includes(lateralAllocation))throw new RangeError('Unsupported lateral allocation mode.');
  const takeoff=createCalmTakeoff(bench,takeoffOptions);
  const model=freeze({version:lateralAllocation==='legacy'?'trainer-calm-climb-1':returnToPath?(steadyWindCompensation?CLIMB_VERSION:'trainer-calm-climb-3'):'trainer-calm-climb-2',windCompensation:steadyWindCompensation?WIND_COMPENSATION:null,pathGuidance:returnToPath?(steadyWindCompensation?COMPENSATED_PATH_GUIDANCE:PATH_GUIDANCE):null,takeoff,envelope:createTrainerEnvelope(bench.air.trainer),
    controller:{targetSpeedMs:15,targetFlightPathDeg:6,speedGain:.12,speedIntegralGain:.025,baseThrottle:.4,pathGain:1.2,pathIntegralGain:.3,baseAlphaDeg:-1.5,lateralAllocation,allocationVersion:lateralAllocation==='nonlinear'?LATERAL_ALLOCATION_VERSION:'legacy-one-degree-secant'},
    mission:{planeHeightM:15,continuousClimbS:3,minClimbRateMs:.5,speedRangeMs:[13,17],flightPathRangeDeg:[4,8],maxBankDeg:3,maxHeadingDeg:3,maxCrossTrackM:2,maxDistanceM:400,clearanceHoldS:.5}});
  known.add(model);return model;
}
function requireModel(model){if(!known.has(model))throw new TypeError('Use createCalmClimb.');}
function flight(model,s,environment=model.takeoff.environment){
  const velocity=s.velocityWorldMs,airspeedMs=Math.hypot(...airRelativeVelocityBody(s,environment.windWorldMs));
  const gammaDeg=Math.atan2(-velocity[2],Math.hypot(velocity[0],velocity[1]))/rad;
  const [roll,pitch,yaw]=eulerFromQuaternion(s.orientationBodyToWorld);
  return {airspeedMs,gammaDeg,climbRateMs:-velocity[2],bankDeg:roll/rad,pitchDeg:pitch/rad,headingDeg:yaw/rad};
}
export function climbGuidance(model,state,integrals={path:0,speed:0},environment=model.takeoff.environment){
  requireModel(model);const v=flight(model,state,environment),c=model.controller;
  if(!Number.isFinite(integrals.path)||!Number.isFinite(integrals.speed))throw new TypeError('Finite guidance integrals required.');
  return {pitchTargetDeg:clamp(v.gammaDeg+clamp(c.baseAlphaDeg+c.pathGain*(c.targetFlightPathDeg-v.gammaDeg)+c.pathIntegralGain*integrals.path,-3,6),-10,15),
    throttle:clamp(c.baseThrottle+c.speedGain*(c.targetSpeedMs-v.airspeedMs)+c.speedIntegralGain*integrals.speed,0,1)};
}
export function runCalmClimb(model,options={}){
  requireModel(model);
  for(const k of Object.keys(options))if(!['maxTimeS','maxSubstepS','airStepS','stopAfter','disturbance','observationEndS','climbCrosswindMs','takeoffCrosswindMs'].includes(k))throw new TypeError(`Unsupported climb option: ${k}.`);
  const {maxTimeS=30,maxSubstepS=.0005,airStepS=.0025,stopAfter='clearance',disturbance=null,climbCrosswindMs=0,
    takeoffCrosswindMs=0,observationEndS=takeoffCrosswindMs===0?null:15}=options;
  if(takeoffCrosswindMs!==0&&(climbCrosswindMs!==0||disturbance!==null||observationEndS!==15||stopAfter!=='clearance')){
    throw new RangeError('Takeoff crosswind requires a 15 s clearance run with the same wind throughout and no disturbance pulse.');
  }
  const airborneEnvironment=steadyClimbEnvironment(model.takeoff.environment,climbCrosswindMs);
  if(climbCrosswindMs!==0&&(observationEndS!==15||stopAfter!=='clearance'))throw new RangeError('Crosswind climb experiments require a 15 s clearance observation.');
  if(!Number.isFinite(maxTimeS)||maxTimeS<=0||maxTimeS>60||!Number.isFinite(airStepS)||airStepS<=0||airStepS>.005||airStepS<.0001||!['climb','clearance'].includes(stopAfter))throw new RangeError('Unsupported climb run settings.');
  const pulse=disturbance===null?null:createClimbDisturbance(model.takeoff.bench.body,disturbance);
  if(observationEndS!==null&&(!Number.isFinite(observationEndS)||observationEndS<12||observationEndS>maxTimeS||Math.abs(observationEndS*100-Math.round(observationEndS*100))>1e-7))throw new RangeError('Observation end must be on a 10 ms tick, between 12 s and the run limit.');
  if(pulse&&(observationEndS===null||observationEndS<pulse.endS+2||stopAfter!=='clearance'))throw new RangeError('Disturbance runs require a clearance mission and at least two seconds of observation after the pulse.');
  const baseline=runCalmTakeoff(model.takeoff,{maxTimeS:Math.min(30,maxTimeS),maxSubstepS,takeoffCrosswindMs});
  const environment=baseline.crosswindTakeoff?baseline.environment:airborneEnvironment;
  const t=model.takeoff,bench=t.bench,m=model.mission,dt=t.controller.periodS;
  let s=baseline.state,actuators=baseline.actuators,energyWh=baseline.energyWh,ok=false,reason=baseline.reason,climbSince=null,sustained=null,clearanceSince=null,clearanceEvent=null;
  const trace=baseline.trace.map(row=>({...row,clearance:aircraftClearance(model.envelope,row.state,m.planeHeightM)}));
  let fullyCalibrated=true,integrals={path:0,speed:0},appliedImpulseBodyNms=[0,0,0],trimBiasRad=0;
  if(baseline.ok)while(s.timeS+dt<=maxTimeS+1e-8){
    // Loop bound uses absolute mission time, including the takeoff phase.
    if(s.timeS+dt>maxTimeS+1e-8)break;
    const start=s.timeS,initial=actuators,previousClearance=aircraftClearance(model.envelope,s,m.planeHeightM);
    try{
      if(pulse&&start>=pulse.startS-1e-8&&!sustained)throw new RangeError('Scheduled disturbance requires an established sustained climb.');
      const guidance=climbGuidance(model,s,integrals,environment),initialCommand=takeoffCommand(t,s,actuators,'airborne',guidance,environment);
      const guidedCommand=model.pathGuidance?returnToPathCommand(bench.body,bench.gravityMs2,t.controller.rollAttitudeGain,s,initialCommand,trimBiasRad,model.pathGuidance):initialCommand;
      const command=model.controller.lateralAllocation==='nonlinear'?refineClimbLateralCommand(bench,s,environment,actuators,guidedCommand):guidedCommand;
      const ramp=actuatorRamp(actuators,command.requested,dt);
      let next=s;const n=Math.ceil(dt/airStepS),h=dt/n;let intervalGood=true,intervalClear=true;
      const evaluate=stage=>{
        const achieved=actuatorRamp(initial,command.requested,clamp(stage.timeS-start,0,dt)).achieved;
        const air=calibratedAirLoads(bench.air,stage,environment,achieved),prop=propulsionLoads(t.propulsion,stage,environment,achieved.throttle);
        if(air.calibrationWeight!==1){fullyCalibrated=false;throw new RangeError('Climb left calibrated airflow.');}
        const contacts=wheelContactLoads(bench.gearProfile.gear,stage);
        if(contacts.contacts.some(c=>c.gapM<=0||c.normalN!==0)||aircraftClearance(model.envelope,stage,0).minimumHeightM<=0)throw new RangeError('Recontact or envelope ground strike during climb.');
        const f=flight(model,stage,environment);
        if(Math.abs(stage.positionWorldM[1])>m.maxCrossTrackM||Math.abs(f.bankDeg)>m.maxBankDeg||Math.abs(f.headingDeg)>m.maxHeadingDeg)throw new RangeError('Straight-climb corridor exceeded.');
        intervalGood&&=f.climbRateMs>=m.minClimbRateMs&&f.airspeedMs>=m.speedRangeMs[0]&&f.airspeedMs<=m.speedRangeMs[1]&&f.gammaDeg>=m.flightPathRangeDeg[0]&&f.gammaDeg<=m.flightPathRangeDeg[1];
        intervalClear&&=aircraftClearance(model.envelope,stage,m.planeHeightM).cleared;
        const moment=add(air.momentBodyNm,prop.momentBodyNm);
        return {forceBodyN:add(air.forceBodyN,prop.forceBodyN),momentBodyNm:pulse?add(moment,disturbanceMomentBodyNm(pulse,stage.timeS)):moment,forceWorldN:[0,0,bench.body.massKg*bench.gravityMs2]};
      };
      for(let i=0;i<n;i++){next=stepRigidBody(bench.body,next,h,evaluate);evaluate(next);}
      const increment=batteryEnergyIncrementWh(t,initial,command.requested,dt);
      if(energyWh+increment>t.propulsion.usableBatteryWh)throw new RangeError('Usable battery energy exhausted.');
      if(next.positionWorldM[0]>m.maxDistanceM)throw new RangeError('Mission distance limit exceeded.');
      s=next;actuators=ramp.achieved;energyWh+=increment;
      const trimUpdate=model.windCompensation?updateWindCompensation(trimBiasRad,command.pathGuidance.crossTrackM,command.pathGuidance.rawBankTargetDeg,ramp,dt):null;
      if(trimUpdate)trimBiasRad=trimUpdate.biasRad;
      if(pulse){const beforeImpulse=disturbanceImpulseBodyNms(pulse,start),afterImpulse=disturbanceImpulseBodyNms(pulse,s.timeS);appliedImpulseBodyNms=appliedImpulseBodyNms.map((v,i)=>v+afterImpulse[i]-beforeImpulse[i]);}
      const f=flight(model,s,environment),clearance=aircraftClearance(model.envelope,s,m.planeHeightM);
      // Bounded integral corrections; no accumulation outward at an output limit.
      const pathError=model.controller.targetFlightPathDeg-f.gammaDeg,speedError=model.controller.targetSpeedMs-f.airspeedMs;
      const alphaCommand=guidance.pitchTargetDeg-flight(model,trace.at(-1).state,environment).gammaDeg;
      if(!((alphaCommand>=6&&pathError>0)||(alphaCommand<=-3&&pathError<0)))integrals.path=clamp(integrals.path+dt*pathError,-12,12);
      if(!((guidance.throttle>=1&&speedError>0)||(guidance.throttle<=0&&speedError<0)))integrals.speed=clamp(integrals.speed+dt*speedError,-8,8);
      if(intervalGood){if(climbSince===null)climbSince=start;}else climbSince=null;
      if(!sustained&&climbSince!==null&&s.timeS-climbSince>=m.continuousClimbS-1e-8)sustained={timeS:s.timeS,fromTimeS:climbSince,positionWorldM:[...s.positionWorldM]};
      if(!previousClearance.cleared&&clearance.cleared)clearanceEvent={timeBracketS:[start,s.timeS],positionWorldM:[...s.positionWorldM],...clearance};
      if(intervalClear){if(clearanceSince===null)clearanceSince=start;}else clearanceSince=null;
      trace.push({timeS:s.timeS,phase:'climb',state:s,actuators,command,guidanceIntegrals:{...integrals},...(trimUpdate?{windCompensation:trimUpdate}:{}),actuatorStatus:{limited:ramp.limited,saturated:ramp.saturated,rateLimited:ramp.rateLimited},...f,clearance,
        ...(pulse?{disturbanceMomentBodyNm:disturbanceMomentBodyNm(pulse,s.timeS)}:{}),air:calibratedAirLoads(bench.air,s,environment,actuators),propulsion:propulsionLoads(t.propulsion,s,environment,actuators.throttle),energyWh});
      const sustainedNow=climbSince!==null&&s.timeS-climbSince>=m.continuousClimbS-1e-8;
      if(sustainedNow&&(stopAfter==='climb'||clearanceSince!==null&&s.timeS-clearanceSince>=m.clearanceHoldS-1e-8)&&(observationEndS===null||s.timeS>=observationEndS-1e-8)){ok=true;break;}
    }catch(error){reason=error.message;break;}
  }
  if(!ok&&!reason)reason='Time limit before requested climb checkpoint.';
  return {ok,reason,checkpoint:stopAfter,modelVersion:model.version,state:s,actuators,energyWh,trace,sustained,clearanceEvent,
    clearance:aircraftClearance(model.envelope,s,m.planeHeightM),fullyCalibrated,controller:model.controller,pathGuidance:model.pathGuidance,windCompensation:model.windCompensation,mission:m,envelope:model.envelope,
    ...(pulse?{disturbance:pulse,appliedImpulseBodyNms}:{}),...(observationEndS===null?{}:{observationEndS}),
    ...(climbCrosswindMs===0?{}:{climbEnvironment:environment,crosswindExperiment:{version:CLIMB_CROSSWIND_VERSION,crosswindMs:climbCrosswindMs,entryTimeS:baseline.state.timeS,scope:'Constant wind in an airborne continuation from the calm first-liftoff state; ground takeoff and wind-entry transient are not validated.'}}),
    ...(baseline.crosswindTakeoff?{climbEnvironment:environment,crosswindExperiment:{
      ...baseline.crosswindTakeoff,entryTimeS:baseline.state.timeS,windStartTimeS:0,
      scope:'Same constant wind from the first ground step through climb. Path settling is timed from climb controller entry.'}}:{}),
    integration:{...baseline.integration,airStepS},baseline:{...baseline,trace:undefined},measuredValidation:false};
}
