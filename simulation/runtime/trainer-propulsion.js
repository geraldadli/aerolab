// Ideal actuator-disk engineering model; no measured propeller/motor map.
import {airRelativeVelocityBody} from './rigid-body.js';
import {positive,finite,freeze,add,cross} from './ground-math.js';
export const PROPULSION_VERSION='trainer-actuator-disk-1';
const known=new WeakSet();
export function createTrainerPropulsion(trainer,{powerLimitW=350}={}){
  if(trainer?.data?.id!=='trainer-3d-v1'||trainer?.body?.massKg!==2.2)throw new TypeError('Requires fixed trainer-3d-v1.');
  if(!Number.isFinite(powerLimitW)||powerLimitW<0||powerLimitW>350)throw new RangeError('Power limit must be 0–350 W.');
  const mp=trainer.data.model.massProperties,motor=mp.components.find(c=>c.name==='Motor and propeller');
  if(!motor)throw new TypeError('Missing motor location.');
  const m=freeze({version:PROPULSION_VERSION,ratedElectricalPowerW:350,powerLimitW,motorEfficiency:.85,diskPowerFactor:.70,
    diameterM:.3048,ratedRpm:10000,spinDirection:1,offsetBodyM:motor.cgBodyM.map((v,i)=>v-mp.cgBodyM[i]),
    avionicsPowerW:5,usableBatteryWh:74*.8,
    evidence:'Legacy illustrative trainer power/diameter/efficiency; assumed RPM=sqrt(power fraction)*10000 and positive body-x propeller spin. No measured validation.'});
  known.add(m);return m;
}
export function propulsionLoads(model,state,environment,throttle){
  if(!known.has(model))throw new TypeError('Use createTrainerPropulsion.');
  finite(throttle,'Achieved throttle');if(throttle<0||throttle>1)throw new RangeError('Throttle must be 0–1.');
  const rho=positive(environment?.densityKgM3,'Density'),flow=add(airRelativeVelocityBody(state,environment.windWorldMs),cross(state.angularVelocityBodyRadS,model.offsetBodyM));
  if(flow[0]<-1e-8)throw new RangeError('Reverse axial propeller flow is unsupported.');
  const axial=Math.max(0,flow[0]),electricalPowerW=Math.min(model.powerLimitW,model.ratedElectricalPowerW*throttle);
  const shaftPowerW=electricalPowerW*model.motorEfficiency,diskPowerW=shaftPowerW*model.diskPowerFactor,area=Math.PI*(model.diameterM/2)**2;
  const induced=t=>Math.sqrt(axial*axial/4+t/(2*rho*area))-axial/2;
  let thrust=0;
  if(diskPowerW>0){
    let lo=0,hi=Math.cbrt(diskPowerW*diskPowerW*2*rho*area);
    for(let i=0;i<42;i++){const mid=(lo+hi)/2;if(mid*(axial+induced(mid))>diskPowerW)hi=mid;else lo=mid;}
    thrust=(lo+hi)/2;
  }
  const rpm=model.ratedRpm*Math.sqrt(electricalPowerW/model.ratedElectricalPowerW),omega=rpm*Math.PI/30;
  const shaftTorqueNm=omega>0?shaftPowerW/omega:0,forceBodyN=[thrust,0,0];
  const thrustMoment=cross(model.offsetBodyM,forceBodyN),reactionMoment=[-model.spinDirection*shaftTorqueNm,0,0];
  const momentBodyNm=add(thrustMoment,reactionMoment),inducedVelocityMs=induced(thrust);
  if(![thrust,...momentBodyNm,inducedVelocityMs,shaftTorqueNm].every(Number.isFinite))throw new RangeError('Nonfinite propulsion load.');
  return {forceBodyN,momentBodyNm,thrustN:thrust,shaftTorqueNm,thrustMomentBodyNm:thrustMoment,reactionMomentBodyNm:reactionMoment,
    electricalPowerW,shaftPowerW,diskPowerW,batteryPowerW:electricalPowerW+model.avionicsPowerW,rpm,inducedVelocityMs,
    diskPowerResidualW:thrust*(axial+inducedVelocityMs)-diskPowerW,axialAirspeedMs:axial,powerLimited:electricalPowerW<model.ratedElectricalPowerW*throttle};
}
