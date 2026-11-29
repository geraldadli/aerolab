import {add,scale} from './ground-math.js';
import {wingSwirlSectionForce} from './trainer-propwash-swirl.js';

export const TAIL_SWIRL_EVIDENCE = Object.freeze({
  version:'trainer-tail-swirl-1',
  wakeProfiles:'https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf',
  tailInteraction:'https://research.tudelft.nl/files/20438993/paper.pdf',
});

export function tailChordAt(geometry, spanM, vertical) {
  const axis = vertical?2:1;
  const location = vertical?spanM:Math.abs(spanM);
  const high = geometry.findIndex(row=>row[axis]>=location);
  if (high===0) return geometry[0][3];
  if (high===-1) return geometry.at(-1)[3];
  const [a,b] = geometry.slice(high-1,high+1);
  return a[3]+(b[3]-a[3])*(location-a[axis])/(b[axis]-a[axis]);
}

export function tailSwirlSectionChange({table,surface,axialOnly,spin,areaM2,chordM,
  incidenceDeg,rho,viscosity,vertical,factors}) {
  // The fin's normal is body y. Use the same section calculation in its
  // x-y plane, matching the sign convention of the existing fin load.
  const inPlane = v=>vertical?[v[0],0,v[1]]:v;
  const effective = {...surface,liftSlopePerRad:surface.liftSlopePerRad*factors[0],
    inducedDragFactor:surface.inducedDragFactor*factors[1]};
  const evaluate = velocity=>wingSwirlSectionForce(table,effective,inPlane(velocity),areaM2,chordM,
    incidenceDeg,rho,viscosity);
  const before = evaluate(axialOnly), after = evaluate(add(axialOnly,spin));
  const delta = add(after.force,scale(before.force,-1));
  return {force:vertical?[delta[0],delta[2],0]:delta,
    angleWithoutDeg:before.angleDeg,angleWithDeg:after.angleDeg,reynolds:after.reynolds,
    confidence:after.confidence,outsideTable:before.outside||after.outside};
}
