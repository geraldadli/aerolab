import {airRelativeVelocityBody,bodyToWorld,loadAtPoint} from './rigid-body.js';
import {add,dot,freeze,scale,vector} from './ground-math.js';

export const GROUND_EFFECT_VERSION = 'trainer-image-wake-ground-effect-1';
const known = new WeakSet();

export function createTrainerGroundEffect(aircraft, table) {
  if (table?.schemaVersion!==1 || table.version!==GROUND_EFFECT_VERSION ||
      aircraft?.search?.candidateId!==table.candidateId ||
      JSON.stringify(aircraft.geometry?.wing)!==JSON.stringify(table.wingGeometry) ||
      JSON.stringify(aircraft.momentReferenceBodyM)!==JSON.stringify(table.momentReferenceBodyM) ||
      aircraft.spanM!==table.referenceSpanM || aircraft.wingAreaM2!==table.wingAreaM2 ||
      aircraft.chordM!==table.chordM) {
    throw new TypeError('Ground-effect table must match the trainer geometry and moment reference.');
  }
  if (![table.projectedSpanM,table.referenceSpanM,table.wingAreaM2,table.chordM,
        table.freeLiftSlopePerRad,table.freeInducedDragPerRad2].every(x=>Number.isFinite(x)&&x>0) ||
      ![table.wingIncidenceDeg,table.sectionZeroLiftDeg].every(Number.isFinite)) {
    throw new TypeError('Invalid ground-effect geometry or free-air data.');
  }
  const pointBodyM = vector(table.pointBodyM,'Ground-effect point');
  const rows = table.heightTable;
  if (!Array.isArray(rows) || rows.length<2 || !rows.every((row,i)=>{
    return [row.heightOverSpan,row.liftFactor,row.inducedDragFactor].every(Number.isFinite) &&
      row.heightOverSpan>0 && row.liftFactor>=1 && row.inducedDragFactor>=0 && row.inducedDragFactor<=1 &&
      (!i || (row.heightOverSpan>rows[i-1].heightOverSpan && row.liftFactor<=rows[i-1].liftFactor &&
        row.inducedDragFactor>=rows[i-1].inducedDragFactor));
  }) || rows.at(-1).liftFactor!==1 || rows.at(-1).inducedDragFactor!==1) {
    throw new TypeError('Ground-effect factors must approach uncorrected free air with increasing height.');
  }
  const model = freeze({version:table.version,candidateId:table.candidateId,pointBodyM,
    projectedSpanM:table.projectedSpanM,referenceSpanM:table.referenceSpanM,wingAreaM2:table.wingAreaM2,chordM:table.chordM,
    wingIncidenceDeg:table.wingIncidenceDeg,sectionZeroLiftDeg:table.sectionZeroLiftDeg,
    freeLiftSlopePerRad:table.freeLiftSlopePerRad,freeInducedDragPerRad2:table.freeInducedDragPerRad2,
    heightTable:rows.map(({heightOverSpan,liftFactor,inducedDragFactor})=>({heightOverSpan,liftFactor,inducedDragFactor}))});
  known.add(model);
  return model;
}

export function applyTrainerGroundEffect(model,state,environment,base) {
  if (!known.has(model)) throw new TypeError('Use createTrainerGroundEffect first.');
  if (base.calibrationWeight===0) return base;

  // The existing flat runway uses world z=0, with positive world z pointing down.
  const heightM = -state.positionWorldM[2]-bodyToWorld(state.orientationBodyToWorld,model.pointBodyM)[2];
  const relativeHeight = heightM/model.projectedSpanM;
  const rows = model.heightTable;
  if (relativeHeight>=rows.at(-1).heightOverSpan) return base;
  if (!Number.isFinite(relativeHeight) || relativeHeight<rows[0].heightOverSpan) {
    throw new RangeError('Wing height is below the supported ground-effect range.');
  }

  let upper = 1;
  while (rows[upper].heightOverSpan<relativeHeight) upper++;
  const low = rows[upper-1], high = rows[upper];
  const fraction = (relativeHeight-low.heightOverSpan)/(high.heightOverSpan-low.heightOverSpan);
  const interpolate = key=>low[key]+fraction*(high[key]-low[key]);
  const alpha = (base.conditions.alphaDeg+model.wingIncidenceDeg-model.sectionZeroLiftDeg)*Math.PI/180;
  const flow = airRelativeVelocityBody(state,environment.windWorldMs);
  const pitchPlaneSpeed = Math.hypot(flow[0],flow[2]);
  const qS = .5*environment.densityKgM3*base.airspeedMs**2*model.wingAreaM2;
  const wingLiftFreeN = qS*model.freeLiftSlopePerRad*alpha;
  const wingInducedDragFreeN = qS*model.freeInducedDragPerRad2*alpha**2;
  const liftDeltaN = base.calibrationWeight*wingLiftFreeN*(interpolate('liftFactor')-1);
  const dragDeltaN = base.calibrationWeight*wingInducedDragFreeN*(interpolate('inducedDragFactor')-1);
  const flowUnit = scale(flow,1/base.airspeedMs);
  const liftUnit = [flow[2]/pitchPlaneSpeed,0,-flow[0]/pitchPlaneSpeed];
  const change = loadAtPoint(add(scale(liftUnit,liftDeltaN),scale(flowUnit,-dragDeltaN)),model.pointBodyM);
  const forceBodyN = add(base.forceBodyN,change.forceBodyN);
  const momentBodyNm = add(base.momentBodyNm,change.momentBodyNm);
  const dragN = -dot(forceBodyN,flowUnit);
  if (!(dragN>=0) || ![...forceBodyN,...momentBodyNm].every(Number.isFinite)) {
    throw new RangeError('Ground-effect correction produced a nonphysical aerodynamic load.');
  }
  const corrected = {forceBodyN,momentBodyNm,dragN,
    groundEffect:{version:model.version,heightM,heightOverSpan:relativeHeight,wingLiftFreeN,wingInducedDragFreeN,liftDeltaN,dragDeltaN}};
  if (base.coefficients) {
    corrected.coefficients = [...forceBodyN.map(n=>n/qS),...momentBodyNm.map((n,i)=>n/(qS*(i===1?model.chordM:model.referenceSpanM)))];
  }
  return {...base,...corrected};
}
