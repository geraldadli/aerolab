// Reduced-order radial profile for the offline trainer installation study.
// Source velocities are figure-read u/U averages at 30, 60, 120, 150, 210,
// 240, 300, and 330 degrees, reduced to four covered angles at r/R > .9.
export const LOW_ADVANCE_WAKE = Object.freeze({
  version:'trainer-low-advance-wake-1',
  source:'https://www.eucass.eu/component/docindexer/?id=5976&task=download#page=4',
  figure:'5(a), ENAC propeller and wing',
  freestreamMs:4.2,
  rpm:8000,
  diameterM:.127,
  stationXOverDiameter:1.7,
  // Reserved radii are excluded from the fit and used in the shape check.
  observed:[
    [0,2.45],[.12,2.475],[.2,2.55],[.3,2.775],[.4,2.80],[.5,2.65],
    [.6,2.399],[.7,2.163],[.8,1.936],[.9,1.611],[1,1.475],[1.1,1.173],
  ],
  reservedRadii:[.2,.6,.8],
  assumedOuterRadiusOverPropellerRadius:1.2,
  returnToIdealAdvanceRatio:.40,
});

const clamp01 = x=>Math.min(1,Math.max(0,x));
const smooth = x=>{const t=clamp01(x);return t*t*(3-2*t);};
const referenceAdvance = LOW_ADVANCE_WAKE.freestreamMs/(LOW_ADVANCE_WAKE.rpm/60*LOW_ADVANCE_WAKE.diameterM);
const profile = LOW_ADVANCE_WAKE.observed
  .filter(([radius])=>!LOW_ADVANCE_WAKE.reservedRadii.includes(radius))
  .map(([radius,ratio])=>[radius,ratio-1]);
profile.push([LOW_ADVANCE_WAKE.assumedOuterRadiusOverPropellerRadius,0]);
const idealShape = radius=>1-smooth((radius-.75)/.5);
function measuredShape(radius) {
  for (let i=1;i<profile.length;i++) {
    const [right,value] = profile[i];
    if (radius<=right) {
      const [left,prior] = profile[i-1];
      return prior+(value-prior)*smooth((radius-left)/(right-left));
    }
  }
  return 0;
}

// Axisymmetric integrals of profile and profile squared. Radius is
// nondimensional, and the common 2*pi factor cancels in the momentum match.
function radialMoments(shape,limit) {
  const step = limit/400;
  let first = 0, second = 0;
  for (let i=0;i<400;i++) {
    const radius = (i+.5)*step;
    const value = shape(radius);
    first += value*radius*step;
    second += value*value*radius*step;
  }
  return [first,second];
}
const [idealFirst,idealSecond] = radialMoments(idealShape,1.25);
const [measuredFirst,measuredSecond] = radialMoments(measuredShape,LOW_ADVANCE_WAKE.assumedOuterRadiusOverPropellerRadius);

export function wakeProfileAt({distanceM,propellerRadiusM,axialMs,rpm,wake}) {
  const ideal = radialDistanceM=>wake.speedIncreaseMs*idealShape(radialDistanceM/wake.radiusM);
  if (distanceM<=0 || wake.speedIncreaseMs===0 || rpm<=0) return ideal;

  const diameterM = 2*propellerRadiusM;
  const advance = axialMs/(rpm/60*diameterM);
  const axialBlend = smooth(distanceM/(diameterM*LOW_ADVANCE_WAKE.stationXOverDiameter));
  const advanceBlend = 1-smooth((advance-referenceAdvance)/(LOW_ADVANCE_WAKE.returnToIdealAdvanceRatio-referenceAdvance));
  const blend = axialBlend*advanceBlend;
  if (blend===0) return ideal;

  // Match the ideal taper's integrated axial excess momentum at this station.
  // This transfers the measured distribution without importing the test motor's thrust.
  const radiusRatio = wake.radiusM/propellerRadiusM;
  const delta = wake.speedIncreaseMs;
  const target = radiusRatio**2*delta*(axialMs*idealFirst+delta*idealSecond);
  const linear = axialMs*measuredFirst;
  const scale = 2*target/(linear+Math.sqrt(linear**2+4*measuredSecond*target));
  return radialDistanceM=>(1-blend)*ideal(radialDistanceM)+blend*scale*measuredShape(radialDistanceM/propellerRadiusM);
}
