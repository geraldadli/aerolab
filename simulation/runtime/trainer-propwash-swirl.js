const rad = Math.PI/180;
const outerRadius = 1.1;
const radialStep = outerRadius/40;
const smooth = x=>{
  const t = Math.max(0,Math.min(1,x));
  return t*t*(3-2*t);
};

export const SWIRL_EVIDENCE = Object.freeze({
  version:'trainer-wing-swirl-1',
  wingResponse:'https://portfolio.erau.edu/files/39868925/Experiments%20of%20Propeller-Induced%20Flow%20Effects%20on%20a%20Low-Reynolds-N.pdf',
  wakeProfiles:'https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf',
  slowPoweredWing:'https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=4',
});

// Solid-body core and smooth outer taper, guided by the shape of the
// measured tangential wake profiles. The absolute speed comes from torque.
const shape = radius=>radius*(1-smooth((radius-.55)/(outerRadius-.55)));
const samples = Array.from({length:40},(_,i)=>{
  const radius = (i+.5)*radialStep;
  const value = shape(radius);
  return {radius,angularWeight:value*radius**2,energyWeight:value**2*radius};
});

export function createWingSwirlField({radiusM,densityKgM3,axialMs,axialIncrease,shaftTorqueNm,
  shaftPowerW,diskPowerW,spinDirection}) {
  let momentum = 0, energy = 0;
  for (const {radius,angularWeight,energyWeight} of samples) {
    const velocity = axialMs+axialIncrease(radius*radiusM);
    momentum += velocity*angularWeight;
    energy += velocity*energyWeight;
  }
  const areaFactor = 2*Math.PI*densityKgM3*radiusM**2*radialStep;
  const torquePerMs = momentum*areaFactor*radiusM;
  const energyPerMsSquared = .5*energy*areaFactor;
  const availablePowerW = Math.max(0,shaftPowerW-diskPowerW);
  const amplitude = torquePerMs>0 && energyPerMsSquared>0 ?
    Math.min(shaftTorqueNm/torquePerMs,Math.sqrt(availablePowerW/energyPerMsSquared)) : 0;

  function velocityAt(lateralM,downM) {
    const radius = Math.hypot(lateralM,downM);
    if (radius===0 || radius>=outerRadius*radiusM) return [0,0,0];
    const factor = spinDirection*amplitude*shape(radius/radiusM)/radius;
    // Air rotates with the propeller. Air-relative aircraft velocity has
    // the opposite sign to the air's motion.
    return [0,factor*downM,-factor*lateralM];
  }
  return {velocityAt,transferredTorqueNm:amplitude*torquePerMs,
    swirlPowerW:amplitude**2*energyPerMsSquared,availablePowerW};
}

function bracket(axis,value) {
  const last = axis.length-1;
  if (value<=axis[0]) return [0,0,0];
  if (value>=axis[last]) return [last,last,0];
  const high = axis.findIndex(x=>x>=value), low = high-1;
  return [low,high,(value-axis[low])/(axis[high]-axis[low])];
}

export function localWingAngleDeg(velocity,incidenceDeg) {
  return Math.atan2(velocity[2],velocity[0])/rad+incidenceDeg;
}

export function wingSwirlSectionForce(table,surface,velocity,areaM2,chordM,incidenceDeg,rho,viscosity) {
  const [x,,z] = velocity, speed = Math.hypot(x,z);
  const angleDeg = localWingAngleDeg(velocity,incidenceDeg);
  const reynolds = rho*speed*chordM/viscosity;
  if (speed===0) return {force:[0,0,0],angleDeg,reynolds,confidence:null,outside:false};
  const [lo,hi,blend] = bracket(table.reynolds,reynolds);
  const [a,b,fraction] = bracket(table.alphaDeg,angleDeg);
  const values = i=>table.rows[i].samples[a].map((value,j)=>value+
    fraction*(table.rows[i].samples[b][j]-value));
  const first = values(lo), second = values(hi);
  const [sectionCl,profileDrag,confidence] = first.map((value,i)=>value+blend*(second[i]-value));
  const slope = table.rows[lo].sectionSlopePerRad+
    blend*(table.rows[hi].sectionSlopePerRad-table.rows[lo].sectionSlopePerRad);
  const cl = sectionCl*surface.liftSlopePerRad/slope;
  const cd = profileDrag+surface.inducedDragFactor*cl**2;
  const qA = .5*rho*speed**2*areaM2;
  const force = [qA*(cl*z-cd*x)/speed,0,qA*(-cl*x-cd*z)/speed];
  const outside = reynolds<table.reynolds[0] || reynolds>table.reynolds.at(-1) ||
    angleDeg<table.alphaDeg[0] || angleDeg>table.alphaDeg.at(-1);
  return {force,angleDeg,reynolds,confidence,outside};
}

export function wingChordAt(wing,spanM) {
  const stations = wing.map(row=>row[1]);
  const [lo,hi,blend] = bracket(stations,Math.abs(spanM));
  return wing[lo][3]+blend*(wing[hi][3]-wing[lo][3]);
}
