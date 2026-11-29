import {airRelativeVelocityBody,bodyToWorld,loadAtPoint} from './rigid-body.js';
import {add,cross,dot,freeze,scale} from './ground-math.js';
import {propulsionLoads} from './trainer-propulsion.js';

export const INSTALLATION_VERSION = 'trainer-tail-axial-wake-1';
const rad = Math.PI/180;
const known = new WeakSet(), same = (a,b)=>JSON.stringify(a)===JSON.stringify(b);
const clamp01 = x=>Math.max(0,Math.min(1,x));
const smooth = x=>{const t=clamp01(x);return t*t*(3-2*t);};

export function createTrainerInstallation(aircraft,table,propulsion,options) {
  if (table?.schemaVersion!==1 || table.version!==INSTALLATION_VERSION ||
      table.candidateId!==aircraft?.search?.candidateId ||
      !same(table.geometry,aircraft.geometry) || !same(table.momentReferenceBodyM,aircraft.momentReferenceBodyM) ||
      !same(table.hinges,aircraft.controls?.hingeFractions)) {
    throw new TypeError('Installation table must match the trainer geometry and controls.');
  }
  if (typeof options?.tailGroundEffect!=='boolean' || typeof options?.propwash!=='boolean' ||
      Object.keys(options).some(key=>!['tailGroundEffect','propwash'].includes(key))) {
    throw new TypeError('Select tailGroundEffect and propwash explicitly.');
  }
  for (const name of ['wing','horizontalTail','verticalTail']) {
    const surface = table.surfaces?.[name];
    if (!surface || ![surface.liftSlopePerRad,surface.inducedDragFactor,surface.profileDrag,surface.spanM,surface.areaM2]
        .every(value=>Number.isFinite(value)&&value>0) || !Number.isFinite(surface.zeroLiftDeg) ||
        !Array.isArray(surface.stations) || !surface.stations.length ||
        !surface.stations.every(row=>Array.isArray(row.pointM) && row.pointM.length===3 &&
          Array.from(row.pointM).every(Number.isFinite) && Number.isFinite(row.incidenceDeg) &&
          Number.isFinite(row.areaM2) && row.areaM2>0)) throw new TypeError('Invalid installation surface data.');
  }
  const model = freeze({table:structuredClone(table),propulsion,referenceLengths:[aircraft.spanM,aircraft.chordM,aircraft.spanM],...options});
  known.add(model);
  return model;
}

// This profile uses the ideal disk and far-wake limits. The in-between
// acceleration is a smooth approximation; the radius preserves tube mass flux.
export function axialWakeAt(distanceM,propellerRadiusM,axialMs,inducedMs) {
  if (![distanceM,propellerRadiusM,axialMs,inducedMs].every(Number.isFinite) ||
      propellerRadiusM<=0 || axialMs<0 || inducedMs<0) throw new RangeError('Invalid axial wake inputs.');
  if (distanceM<0 || inducedMs===0) return {speedIncreaseMs:0,radiusM:propellerRadiusM};
  const speedIncreaseMs = inducedMs*(1+distanceM/Math.hypot(distanceM,propellerRadiusM));
  const radiusM = propellerRadiusM*Math.sqrt((axialMs+inducedMs)/(axialMs+speedIncreaseMs));
  return {speedIncreaseMs,radiusM};
}

function wakeDownwash(x,z,edges,circulation) {
  let value = 0;
  let y0 = -edges[0], range0 = Math.hypot(x,y0,z);
  const trailing = (y,r)=>y===0?0:y/(y*y+z*z)*(1+x/r);
  let trailing0 = trailing(y0,range0);
  for (const [i,gamma] of circulation.entries()) {
    const y1 = -edges[i+1], range1 = Math.hypot(x,y1,z);
    const trailing1 = trailing(y1,range1);
    const bound = x/(x*x+z*z)*(y0/range0-y1/range1);
    value += gamma*(bound+trailing0-trailing1);
    y0 = y1;
    range0 = range1;
    trailing0 = trailing1;
  }
  return value/(4*Math.PI);
}

function atHeight(rows,heightOverSpan) {
  if (heightOverSpan<=rows[0][0]) return rows[0].slice(1);
  const i = rows.findIndex(row=>row[0]>heightOverSpan);
  if (i===-1) return [1,1];
  const [h0,...a] = rows[i-1], [h1,...b] = rows[i];
  const w = (heightOverSpan-h0)/(h1-h0);
  return a.map((v,i)=>v+w*(b[i]-v));
}

function tailDownwash(model,state,base,flow) {
  const {wingWake:wing,surfaces:{horizontalTail:tail}} = model.table;
  const height = point=>-state.positionWorldM[2]-bodyToWorld(state.orientationBodyToWorld,point)[2];
  const wingHeight = height(wing.pointBodyM), tailHeight = height(tail.pointM);
  if (!model.tailGroundEffect || base.calibrationWeight===0) {
    return {free:0,near:0,tailHeight,tailFactors:[1,1]};
  }
  const alpha = Math.atan2(flow[2],flow[0]);
  const velocity = Math.max(0,flow[0])*(alpha+rad*(wing.wingIncidenceDeg-wing.sectionZeroLiftDeg));
  const x = wing.pointBodyM[0]-tail.pointM[0];
  const heightOverSpan = wingHeight/wing.projectedSpanM;
  const fade = 1-smooth(heightOverSpan-1);
  const freeProfile = wing.freeCirculationPerSpeedPerRadM;
  const free = velocity*wakeDownwash(x,tailHeight-wingHeight,wing.stripEdgesM,freeProfile);
  if (fade===0) return {free,near:free,tailHeight,tailFactors:atHeight(tail.heights,tailHeight/tail.spanM)};
  const nearProfile = atHeight(wing.circulationRows,heightOverSpan);
  const direct = wakeDownwash(x,tailHeight-wingHeight,wing.stripEdgesM,nearProfile);
  const image = wakeDownwash(x,tailHeight+wingHeight,wing.stripEdgesM,nearProfile);
  return {free,near:velocity*(direct-fade*image),tailHeight,
    tailFactors:atHeight(tail.heights,tailHeight/tail.spanM)};
}

function flapEffectiveness(hinge) {
  const theta = Math.acos(1-2*hinge);
  return (Math.PI-theta+Math.sin(theta))/Math.PI;
}

function surfaceForce(surface,vertical,velocity,area,incidenceDeg,deflectionDeg,rho,factors=[1,1]) {
  const x = velocity[0], other = velocity[vertical?1:2], speed = Math.hypot(x,other);
  if (speed===0) return [0,0,0];
  const alpha = Math.atan2(other,x)+(incidenceDeg+deflectionDeg-surface.zeroLiftDeg)*rad;
  const cl = surface.liftSlopePerRad*factors[0]*Math.sin(alpha)*Math.cos(alpha);
  const cd = surface.profileDrag+surface.inducedDragFactor*factors[1]*cl**2;
  const qA = .5*rho*speed**2*area;
  const axial = qA*(cl*other-cd*x)/speed, normal = qA*(-cl*x-cd*other)/speed;
  return vertical ? [axial,normal,0] : [axial,0,normal];
}

const cache = new WeakMap();
function propellerFor(model,state,environment,throttle) {
  const last = cache.get(model);
  if (last?.state===state && last.environment===environment && last.throttle===throttle) return last.prop;
  const prop = propulsionLoads(model.propulsion,state,environment,throttle);
  cache.set(model,{state,environment,throttle,prop});
  return prop;
}

export function applyTrainerInstallation(model,state,environment,controls,base) {
  if (!known.has(model)) throw new TypeError('Use createTrainerInstallation first.');
  if (!model.tailGroundEffect && !model.propwash) return base;
  const {table:{surfaces,hinges},propulsion} = model;
  const flow = airRelativeVelocityBody(state,environment.windWorldMs);
  const omega = state.angularVelocityBodyRadS, rho = environment.densityKgM3;
  const elevator = flapEffectiveness(hinges.elevator)*controls.elevatorDeg;
  const rudder = flapEffectiveness(hinges.rudder)*controls.rudderDeg;
  const prop = model.propwash ? propellerFor(model,state,environment,controls.throttle) : null;
  const downwash = tailDownwash(model,state,base,flow);
  const diagnostics = {version:INSTALLATION_VERSION,tailHeightM:downwash.tailHeight,freeDownwashMs:downwash.free,
    nearDownwashMs:downwash.near,tailInterferencePitchNm:0,tailGroundEffectPitchNm:0,propwashPitchNm:0,propwashMaxAxialIncreaseMs:0,
    propwashAffectedAreaM2:{wing:0,horizontalTail:0,verticalTail:0}};
  let force = [...base.forceBodyN], moment = [...base.momentBodyNm];

  function applyDifference(before,after,point,weight=1) {
    const delta = loadAtPoint(scale(after.map((value,i)=>value-before[i]),weight),point);
    force = add(force,delta.forceBodyN);
    moment = add(moment,delta.momentBodyNm);
    return delta.momentBodyNm[1];
  }

  const tail = surfaces.horizontalTail;
  if (model.tailGroundEffect && base.calibrationWeight>0) {
    const [x,y,z] = add(flow,cross(omega,tail.pointM));
    const isolated = surfaceForce(tail,false,[x,y,z],tail.areaM2,0,elevator,rho);
    const free = surfaceForce(tail,false,[x,y,z-downwash.free],tail.areaM2,0,elevator,rho);
    const near = surfaceForce(tail,false,[x,y,z-downwash.near],tail.areaM2,0,elevator,rho,downwash.tailFactors);
    // The archived AeroBuildup treats each surface independently. Add the
    // free-air wing-to-tail interaction once, then the separate ground increment.
    diagnostics.tailInterferencePitchNm = applyDifference(isolated,free,tail.pointM,base.calibrationWeight);
    diagnostics.tailGroundEffectPitchNm = applyDifference(free,near,tail.pointM,base.calibrationWeight);
  }

  if (prop && prop.inducedVelocityMs>0) {
    const atDisk = add(flow,cross(omega,propulsion.offsetBodyM));
    for (const [name,surface] of Object.entries(surfaces)) {
      const vertical = name==='verticalTail', horizontalTail = name==='horizontalTail';
      const deflection = vertical ? rudder : horizontalTail ? elevator : 0;
      const factors = horizontalTail ? downwash.tailFactors : [1,1];
      for (const {pointM,areaM2,incidenceDeg} of surface.stations) {
        const x = propulsion.offsetBodyM[0]-pointM[0];
        const wake = axialWakeAt(x,propulsion.diameterM/2,prop.axialAirspeedMs,prop.inducedVelocityMs);
        if (wake.speedIncreaseMs===0) continue;
        const time = x/(prop.axialAirspeedMs+wake.speedIncreaseMs);
        const radialDistance = Math.hypot(pointM[1]-propulsion.offsetBodyM[1]+atDisk[1]*time,
          pointM[2]-propulsion.offsetBodyM[2]+atDisk[2]*time);
        const weight = 1-smooth((radialDistance/wake.radiusM-.75)/.5);
        if (weight===0) continue;
        const increase = wake.speedIncreaseMs*weight;
        diagnostics.propwashMaxAxialIncreaseMs = Math.max(diagnostics.propwashMaxAxialIncreaseMs,increase);
        diagnostics.propwashAffectedAreaM2[name] += areaM2*weight;
        const local = add(flow,cross(omega,pointM));
        if (horizontalTail) local[2] -= downwash.near;
        const before = surfaceForce(surface,vertical,local,areaM2,incidenceDeg,deflection,rho,factors);
        const after = surfaceForce(surface,vertical,[local[0]+increase,local[1],local[2]],areaM2,incidenceDeg,deflection,rho,factors);
        diagnostics.propwashPitchNm += applyDifference(before,after,pointM);
      }
    }
  }

  if (![...force,...moment].every(Number.isFinite)) throw new RangeError('Nonfinite tail or propwash correction.');
  const corrected = {...base,forceBodyN:force,momentBodyNm:moment,installation:diagnostics};
  if (base.airspeedMs>0) {
    corrected.dragN = -dot(force,flow)/base.airspeedMs;
    if (base.coefficients) {
      const qS = .5*rho*base.airspeedMs**2*model.table.wingWake.wingAreaM2;
      const momentLengths = model.referenceLengths;
      corrected.coefficients = [...force.map(f=>f/qS),...moment.map((m,i)=>m/(qS*momentLengths[i]))];
    }
  }
  return corrected;
}
