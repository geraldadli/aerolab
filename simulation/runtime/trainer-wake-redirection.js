import {add,dot,scale} from './ground-math.js';
import {worldToBody} from './rigid-body.js';

export const WAKE_REDIRECTION = Object.freeze({
  version:'trainer-wing-runway-wake-1',
  wingSource:'https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=14',
  groundSource:'https://link.springer.com/article/10.1007/s12650-017-0439-1',
  wingLeadingEdgeXOverDiameter:.055/.127,
  wingSurveyXOverDiameter:1.7,
  wingMidplaneBlendOverRadius:.15,
});

const smooth = value=>{
  const t = Math.min(1,Math.max(0,value));
  return t*t*(3-2*t);
};

// Approximate experimental crosses in ENAC Figure 13, in radii.
// Use the nearest low-J measurement below J=.25 and fade out above J=.6.
const displacements = [[.25,.18],[.4,.16],[.6,.055],[.8,0]];
export function wingWakeDisplacement({advanceRatio,distancePastLeadingEdgeM,diameterM}) {
  if (advanceRatio>=.8 || distancePastLeadingEdgeM<=0) return 0;
  let measured = displacements[0][1];
  const upper = displacements.findIndex(([j])=>j>=advanceRatio);
  if (upper>0) {
    const [j0,s0] = displacements[upper-1], [j1,s1] = displacements[upper];
    measured = s0+(s1-s0)*smooth((advanceRatio-j0)/(j1-j0));
  }
  const referenceRun = WAKE_REDIRECTION.wingSurveyXOverDiameter-WAKE_REDIRECTION.wingLeadingEdgeXOverDiameter;
  return measured*diameterM/2*smooth(distancePastLeadingEdgeM/(referenceRun*diameterM));
}

// Fold below-runway excess momentum back into the upper half-space. For a
// parallel wake this preserves the integral above a flat slip wall. The
// normal component of the reflected velocity cancels at the wall.
export function reflectedWakeVelocity(directMs,imageMs,axialMs,worldDownBody) {
  if (imageMs===0) return [directMs,0,0];
  const imageFlux = imageMs*(axialMs+imageMs);
  const totalFlux = directMs*(axialMs+directMs)+imageFlux;
  const speed = 2*totalFlux/(axialMs+Math.sqrt(axialMs**2+4*totalFlux));
  const normalScale = -2*worldDownBody[0]*imageFlux/totalFlux;
  return scale(add([1,0,0],scale(worldDownBody,normalScale)),speed);
}

export function createWakeRedirectionSampler({mode,state,table,propulsion,prop,sampleAxial}) {
  const wing = mode==='wing' || mode==='both', runway = mode==='runway' || mode==='both';
  const downBody = runway?worldToBody(state.orientationBodyToWorld,[0,0,1]):null;
  const [rootX,,rootZ,rootChord,incidenceDeg] = table.geometry.wing[0];
  const [cgX,,cgZ] = table.momentReferenceBodyM;
  const rootLeadingX = -rootX-cgX, rootLeadingZ = -rootZ-cgZ;
  const incidence = incidenceDeg*Math.PI/180;
  const advanceRatio = prop.axialAirspeedMs/(prop.rpm/60*propulsion.diameterM);
  const smoothingM = WAKE_REDIRECTION.wingMidplaneBlendOverRadius*propulsion.diameterM/2;

  function unreflected(point) {
    const distancePastLeadingEdgeM = rootLeadingX-point[0];
    const displacementM = wing ? wingWakeDisplacement({advanceRatio,distancePastLeadingEdgeM,diameterM:propulsion.diameterM}) : 0;
    const wingHeight = rootLeadingZ+Math.min(rootChord*Math.cos(incidence),distancePastLeadingEdgeM)*Math.tan(incidence);
    // Wake on the top and bottom moves in opposite directions with the propeller swirl.
    const wingShiftM = -propulsion.spinDirection*displacementM*Math.tanh((point[2]-wingHeight)/smoothingM);
    return {...sampleAxial(point,wingShiftM),wingShiftM};
  }

  return point=>{
    const direct = unreflected(point);
    const height = runway?-state.positionWorldM[2]-dot(downBody,point):0;
    const image = runway && height>=0 ? unreflected(add(point,scale(downBody,2*height))).increaseMs : 0;
    return {velocity:reflectedWakeVelocity(direct.increaseMs,image,prop.axialAirspeedMs,downBody),
      nominalIncreaseMs:direct.nominalIncreaseMs,wingShiftM:direct.wingShiftM,reflectedIncreaseMs:image};
  };
}
