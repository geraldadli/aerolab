export const wingWakeTransition={startAxialMs:9.5,fullAxialMs:10.75,afterRotationS:.20};

function smooth(value){
  const t=Math.max(0,Math.min(1,value));
  return t*t*(3-2*t);
}

export function wingWakeBoundAt(bound,axialMs,secondsSinceRotation){
  const {startAxialMs,fullAxialMs,afterRotationS}=wingWakeTransition;
  const speedWeight=smooth((axialMs-startAxialMs)/(fullAxialMs-startAxialMs));
  const rotationFade=secondsSinceRotation==null?1:1-smooth(secondsSinceRotation/afterRotationS);
  const weight=speedWeight*rotationFade;
  const [a,b]=bound.thrustRatioKnots;
  const f=Math.max(0,Math.min(1,(axialMs-a.speedMs)/(b.speedMs-a.speedMs)));
  const thrustRatio=a.ratio+f*(b.ratio-a.ratio);
  return {thrustRatio:1+weight*(thrustRatio-1),momentumFraction:1+weight*(bound.momentumFraction-1),weight};
}

export function scaleWakeExcess(axialMs,excessMs,fraction){
  if(fraction===1||excessMs===0)return excessMs;
  const flux=fraction*excessMs*(axialMs+excessMs);
  return 2*flux/(axialMs+Math.sqrt(axialMs**2+4*flux));
}
