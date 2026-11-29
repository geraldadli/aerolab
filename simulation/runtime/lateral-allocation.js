// Bounded nonlinear moment allocation. Attitude gains and actuator dynamics
// are unchanged; solve the actual roll/yaw moments at the requested elevator.
import {calibratedAirLoads} from './calibrated-air.js';
export const LATERAL_ALLOCATION_VERSION='trainer-nonlinear-lateral-allocation-1';
export const ALLOCATION_TOLERANCE_NM=1e-7;
const bound=4,clamp=x=>Math.max(-bound,Math.min(bound,x)),norm=v=>Math.hypot(...v);
export function solveLateralMoments(momentAt,target,initial){
  if(typeof momentAt!=='function'||!Array.isArray(target)||target.length!==2||!target.every(Number.isFinite)||!Array.isArray(initial)||initial.length!==2||!initial.every(Number.isFinite))throw new TypeError('Finite roll/yaw target and control seed required.');
  const evaluate=u=>{
    if(u.some(v=>v < -bound||v > bound))throw new RangeError('Allocation tried an unsupported control position.');
    const m=momentAt(u[0],u[1]);if(!Array.isArray(m)||m.length!==2||!m.every(Number.isFinite))throw new RangeError('Nonfinite allocation moments.');
    return m.map((v,i)=>v-target[i]);
  };
  let u=initial.map(clamp),residual=evaluate(u),iterations=0;
  const initialResidualNm=[...residual];
  for(;iterations<10&&norm(residual)>ALLOCATION_TOLERANCE_NM;iterations++){
    const columns=[0,1].map(i=>{
      const lo=[...u],hi=[...u];lo[i]=clamp(u[i]-.01);hi[i]=clamp(u[i]+.01);
      const a=evaluate(lo),b=evaluate(hi);return b.map((v,k)=>(v-a[k])/(hi[i]-lo[i]));
    });
    const [a,b]=columns,det=a[0]*b[1]-b[0]*a[1];
    if(Math.abs(det)<1e-10)throw new RangeError('Insufficient nonlinear lateral control authority.');
    const delta=[(-residual[0]*b[1]+b[0]*residual[1])/det,(-a[0]*residual[1]+residual[0]*a[1])/det];
    const scale=1/Math.max(1,...delta.map(Math.abs));let accepted=false;
    for(let step=scale;step>=scale/128;step/=2){
      const candidate=u.map((v,i)=>clamp(v+step*delta[i])),next=evaluate(candidate);
      if(norm(next)<norm(residual)){u=candidate;residual=next;accepted=true;break;}
    }
    if(!accepted)throw new RangeError('Lateral moment target is not reachable within supported control limits.');
  }
  if(norm(residual)>ALLOCATION_TOLERANCE_NM)throw new RangeError('Nonlinear lateral allocation did not converge.');
  return {aileronDeg:u[0],rudderDeg:u[1],iterations,initialResidualNm,residualNm:residual,toleranceNm:ALLOCATION_TOLERANCE_NM,version:LATERAL_ALLOCATION_VERSION};
}
export function refineClimbLateralCommand(bench,state,environment,actuators,command){
  const elevatorDeg=command.requested.elevatorDeg;
  if(!Number.isFinite(elevatorDeg)||elevatorDeg < -12||elevatorDeg > 5)throw new RangeError('Pitch request exceeds supported limits before lateral allocation.');
  const momentAt=(aileronDeg,rudderDeg)=>{
    const air=calibratedAirLoads(bench.air,state,environment,{...actuators,elevatorDeg,aileronDeg,rudderDeg});
    if(air.calibrationWeight!==1)throw new RangeError('Nonlinear climb allocation requires calibrated airflow.');
    return [air.momentBodyNm[0],air.momentBodyNm[2]];
  };
  const allocation=solveLateralMoments(momentAt,[command.targetAeroMomentBodyNm[0],command.targetAeroMomentBodyNm[2]],[command.requested.aileronDeg,command.requested.rudderDeg]);
  return {...command,requested:{...command.requested,aileronDeg:allocation.aileronDeg,rudderDeg:allocation.rudderDeg},lateralAllocation:allocation};
}
