import { combineMassProperties, bodyToWorld, quaternionFromEuler } from './runtime/rigid-body.js';

export const GRAVITY_MS2 = 9.80665;

export function loadedMassProperties(reference, payload) {
  if (!payload) return reference;
  const { massKg, cgBodyM, dimensionsM } = payload;
  if (!Number.isFinite(massKg) || massKg <= 0 ||
      !Array.isArray(cgBodyM) || cgBodyM.length !== 3 || !cgBodyM.every(Number.isFinite) ||
      !Array.isArray(dimensionsM) || dimensionsM.length !== 3 || !dimensionsM.every(size => Number.isFinite(size) && size > 0)) {
    throw new RangeError('Expected a positive payload mass and valid cuboid geometry.');
  }
  const inertiaBodyKgM2 = dimensionsM.map((_, i) => dimensionsM.map((_, j) =>
    i === j ? massKg * dimensionsM.reduce((sum, size, axis) => axis === i ? sum : sum + size ** 2, 0) / 12 : 0));
  const components = [...reference.components,
    { name: 'Payload', massKg, cgBodyM: [...cgBodyM], dimensionsM: [...dimensionsM], inertiaBodyKgM2,
      distribution: 'uniform equivalent cuboid', evidence: 'assumed' }];
  return { ...combineMassProperties(components), components, evidence: 'Same assumed trainer components plus a secured cuboid payload.' };
}

function parkedAt(wheels, weightN, stiffness, runwayDownM, rollRad, pitchRad) {
  const attitude = quaternionFromEuler(rollRad, pitchRad, 0);
  const offsets = wheels.map(wheel => bodyToWorld(attitude, wheel.offsetBodyM));
  const height = (offsets.reduce((sum, offset, i) => sum + offset[2] * wheels[i].springNPerM, 0) - weightN) / stiffness;
  const wheelLoadsN = offsets.map((offset, i) => (offset[2] - height) * wheels[i].springNPerM);
  const rollResidualNm = offsets.reduce((sum, offset, i) => sum - offset[1] * wheelLoadsN[i], 0);
  const residualNm = offsets.reduce((sum, offset, i) => sum + offset[0] * wheelLoadsN[i], 0);
  return { rollRad, pitchRad, attitude, positionWorldM: [0, 0, runwayDownM - height], wheelLoadsN, rollResidualNm, residualNm };
}

function checkParked(wheels, balanced) {
  if (Math.hypot(balanced.rollResidualNm, balanced.residualNm) > 1e-8 ||
      !balanced.wheelLoadsN.every((load, i) => load > 0 && load / wheels[i].springNPerM < wheels[i].maxCompressionM)) {
    throw new RangeError('Payload is outside the supported parked gear conditions.');
  }
  return balanced;
}

// Solve the parked, level-runway force and pitch balance for symmetric tricycle gear.
export function settleLongitudinalGear(wheels, massKg, runwayDownM = 0) {
  if (wheels.length !== 3) throw new RangeError('Expected tricycle gear.');
  const [left, right, nose] = wheels.map(wheel => wheel.offsetBodyM);
  if (left[0] !== right[0] || left[1] !== -right[1] || left[2] !== right[2] || nose[1] !== 0 ||
      wheels[0].springNPerM !== wheels[1].springNPerM) throw new RangeError('Expected symmetric centreline loading.');
  const weightN = massKg * GRAVITY_MS2;
  const stiffness = wheels.reduce((sum, wheel) => sum + wheel.springNPerM, 0);
  const at = pitchRad => parkedAt(wheels, weightN, stiffness, runwayDownM, 0, pitchRad);
  let lo = -.05, hi = .05;
  if (at(lo).residualNm * at(hi).residualNm >= 0) throw new RangeError('Could not bracket parked pitch.');
  const lowSign = Math.sign(at(lo).residualNm);
  for (let i = 0; i < 45; i++) {
    const mid = (lo + hi) / 2;
    if (Math.sign(at(mid).residualNm) === lowSign) lo = mid;
    else hi = mid;
  }
  return checkParked(wheels, at((lo + hi) / 2));
}

// With lateral payload, roll and pitch must settle together at the same parked height.
export function settleOffsetGear(wheels, massKg, runwayDownM = 0) {
  if (wheels.length !== 3) throw new RangeError('Expected tricycle gear.');
  const weightN = massKg * GRAVITY_MS2;
  const stiffness = wheels.reduce((sum, wheel) => sum + wheel.springNPerM, 0);
  const at = (roll, pitch) => parkedAt(wheels, weightN, stiffness, runwayDownM, roll, pitch);
  let roll = 0, pitch = 0;
  const step = 1e-6;
  for (let i = 0; i < 10; i++) {
    const state = at(roll, pitch);
    const { rollResidualNm: mx, residualNm: my } = state;
    if (Math.hypot(mx, my) < 1e-10) return checkParked(wheels, state);
    const changedRoll = at(roll + step, pitch);
    const changedPitch = at(roll, pitch + step);
    const a = (changedRoll.rollResidualNm - mx) / step;
    const b = (changedPitch.rollResidualNm - mx) / step;
    const c = (changedRoll.residualNm - my) / step;
    const d = (changedPitch.residualNm - my) / step;
    const determinant = a * d - b * c;
    if (Math.abs(determinant) < 1e-9) break;
    roll += (b * my - d * mx) / determinant;
    pitch += (c * mx - a * my) / determinant;
    if (Math.max(Math.abs(roll), Math.abs(pitch)) > .05) break;
  }
  throw new RangeError('Could not find a supported parked roll and pitch.');
}
