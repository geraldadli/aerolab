// Position-error trim: no access to declared wind, pulse or future trajectory.
export const WIND_COMPENSATION=Object.freeze({version:'trainer-bounded-lateral-trim-1',integralGainRadPerMs:1.2**5/(4*9.80665),maxBiasDeg:3,maxRateDegS:1});
export function updateWindCompensation(biasRad,crossTrackM,rawBankTargetDeg,actuatorStatus,dt){
  const c=WIND_COMPENSATION,rad=Math.PI/180,limit=c.maxBiasDeg*rad;
  if(![biasRad,crossTrackM,rawBankTargetDeg,dt].every(Number.isFinite)||Math.abs(biasRad)>limit+1e-12||dt<=0||dt>.1)throw new RangeError('Invalid lateral trim state or timestep.');
  const desired=-c.integralGainRadPerMs*crossTrackM*dt;
  const delta=Math.max(-c.maxRateDegS*rad*dt,Math.min(c.maxRateDegS*rad*dt,desired));
  const outputBlocked=(rawBankTargetDeg>=2&&delta>0)||(rawBankTargetDeg<=-2&&delta<0);
  const actuatorBlocked=['aileronDeg','rudderDeg'].some(k=>actuatorStatus?.saturated?.[k]||actuatorStatus?.rateLimited?.[k]);
  // Permit unwinding toward zero, but never build trim while a lateral actuator lags.
  const held=outputBlocked||(actuatorBlocked&&biasRad*delta>=0);
  let next=held?biasRad:Math.max(-limit,Math.min(limit,biasRad+delta));
  if(actuatorBlocked&&biasRad*delta<0&&biasRad*next<0)next=0;
  return {biasRad:next,biasDeg:next/rad,held,outputBlocked,actuatorBlocked,atBound:Math.abs(next)>=limit-1e-12,rateLimited:Math.abs(desired)>c.maxRateDegS*rad*dt};
}
