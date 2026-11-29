import {createRigidBody,createState,stepRigidBody,bodyToWorld,worldToBody,invariants} from '../../simulation/runtime/rigid-body.js';
export const norm=v=>Math.hypot(...v);
export const difference=(a,b)=>norm(a.map((v,i)=>v-b[i]));
export const orientationError=(a,b)=>Math.max(...[[1,0,0],[0,1,0],[0,0,1]].map(v=>difference(bodyToWorld(a,v),bodyToWorld(b,v))));
export const emptyLoads=()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,0],momentBodyNm:[0,0,0]});
export function state(overrides={}){return createState({timeS:0,positionWorldM:[0,0,0],velocityWorldMs:[0,0,0],orientationBodyToWorld:[1,0,0,0],angularVelocityBodyRadS:[0,0,0],...overrides});}
export function propagate(body,initial,durationS,dtS,loads=emptyLoads,observe=()=>{}){
  const count=Math.round(durationS/dtS);
  if(count<1||Math.abs(count*dtS-durationS)>1e-9)throw new Error('Fixture duration must be divisible by dt.');
  let result=initial;
  for(let i=0;i<count;i++){result=stepRigidBody(body,result,dtS,loads);observe(result);}
  return result;
}
export function caseLoads(spec){return s=>{
  const wave=Math.sin((spec.frequencyRadS||0)*s.timeS),vb=worldToBody(s.orientationBodyToWorld,s.velocityWorldMs);
  return {forceBodyN:spec.forceBodyN.map((v,i)=>v+(spec.forceAmplitudeN?.[i]||0)*wave-(spec.linearDragNsM||0)*vb[i]),
    forceWorldN:spec.forceWorldN,
    momentBodyNm:spec.momentBodyNm.map((v,i)=>v+(spec.momentAmplitudeNm?.[i]||0)*wave-(spec.angularDampingNms||0)*s.angularVelocityBodyRadS[i])};
};}
export function referenceErrors(c,dt=.005){
  const body=createRigidBody(c),loads=caseLoads(c.loads);
  let actual=createState(c.initial),worst={positionM:0,velocityMs:0,angularVelocityRadS:0,orientationVector:0};
  for(const sample of c.samples.slice(1)){
    actual=propagate(body,actual,.1,dt,loads);
    worst.positionM=Math.max(worst.positionM,difference(actual.positionWorldM,sample.positionWorldM));
    worst.velocityMs=Math.max(worst.velocityMs,difference(actual.velocityWorldMs,sample.velocityWorldMs));
    worst.angularVelocityRadS=Math.max(worst.angularVelocityRadS,difference(actual.angularVelocityBodyRadS,sample.angularVelocityBodyRadS));
    worst.orientationVector=Math.max(worst.orientationVector,orientationError(actual.orientationBodyToWorld,sample.orientationBodyToWorld));
  }
  return worst;
}
export function convergence(c){
  const body=createRigidBody(c),end=c.samples.at(-1),loads=caseLoads(c.loads);
  const samples=[.04,.02,.01].map(dtS=>{
    const actual=propagate(body,createState(c.initial),c.durationS,dtS,loads);
    // Fixed SI-unit fixture diagnostic, not a physically dimensionless score.
    const error=difference(actual.positionWorldM,end.positionWorldM)+difference(actual.velocityWorldMs,end.velocityWorldMs)+
      difference(actual.angularVelocityBodyRadS,end.angularVelocityBodyRadS)+orientationError(actual.orientationBodyToWorld,end.orientationBodyToWorld);
    return {dtS,error};
  });
  return {samples,ratios:[samples[0].error/samples[1].error,samples[1].error/samples[2].error]};
}
export function conservation(dtS){
  const body=createRigidBody({massKg:2,inertiaBodyKgM2:[[.24,.012,-.018],[.012,.31,.009],[-.018,.009,.4]]});
  const initial=state({angularVelocityBodyRadS:[1.3,-.8,1.1],velocityWorldMs:[3,2,-1]});
  const before=invariants(body,initial);let energy=0,momentum=0,normError=0;
  propagate(body,initial,10,dtS,emptyLoads,s=>{
    const after=invariants(body,s);
    energy=Math.max(energy,Math.abs(after.rotationalEnergyJ-before.rotationalEnergyJ)/before.rotationalEnergyJ);
    momentum=Math.max(momentum,difference(after.angularMomentumWorldKgM2S,before.angularMomentumWorldKgM2S)/norm(before.angularMomentumWorldKgM2S));
    normError=Math.max(normError,Math.abs(norm(s.orientationBodyToWorld)-1));
  });
  return {dtS,maxRelativeEnergyDrift:energy,maxRelativeMomentumDrift:momentum,maxQuaternionNormError:normError};
}
