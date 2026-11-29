// Limit the integrator's outward increment to the remaining command authority.
// Inward correction can unwind a saturated command. The two pitch bounds are
// expressed as angles of attack relative to the current flight path.
export function integrateClimbPathAtLimit(integral, increment, demandDeg, gammaDeg, integralGain) {
  const lowerDeg = Math.max(-3,-10-gammaDeg);
  const upperDeg = Math.min(6,15-gammaDeg);
  if (increment < 0) {
    const authority = Math.max(0,demandDeg-lowerDeg)/integralGain;
    increment = Math.max(increment,-authority);
  } else if (increment > 0) {
    const authority = Math.max(0,upperDeg-demandDeg)/integralGain;
    increment = Math.min(increment,authority);
  }
  return Math.max(-12,Math.min(12,integral+increment));
}

// A slew ramp becomes flat when it reaches the target. End a solver step
// there so its force evaluations do not straddle the change in slope.
export function climbSubstepEnds(periodS, maxStepS, rampEndsS) {
  const count = Math.ceil(periodS/maxStepS);
  const step = periodS/count;
  const epsilon = 1e-10;
  const ends = Array.from({length:count-1},(_,i)=>(i+1)*step);
  ends.push(...rampEndsS.filter(end=>end>epsilon&&end<periodS-epsilon));
  ends.sort((a,b)=>a-b);
  ends.push(periodS);
  return ends.filter((end,i)=>i===0||end-ends[i-1]>epsilon);
}
