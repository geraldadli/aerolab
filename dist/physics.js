// A small-angle finite-wing teaching model. Coefficients below are illustrative,
// not measured NACA polars. See the Model & assumptions view and README.
import { lookupAirfoil } from './airfoil-data.js';
import { AIRFOIL_NAMES } from './airfoil-experiments.js';

export const PROFILES = Object.freeze({
  symmetric: { name: 'Symmetric', section: '0012-inspired', camber: 0, position: 0.4, thickness: 0.12, zeroLiftDeg: 0, cd0: 0.012 },
  cambered: { name: 'Mild camber', section: '2412-inspired', camber: 0.02, position: 0.4, thickness: 0.12, zeroLiftDeg: -2, cd0: 0.014 },
  highcamber: { name: 'High camber', section: '4415-inspired', camber: 0.04, position: 0.4, thickness: 0.15, zeroLiftDeg: -4, cd0: 0.018 }
});
export const DEFAULTS = Object.freeze({ profile: 'cambered', speed: 30, alpha: 5, area: 16, aspect: 8, altitude: 0 });
export const LIMITS = Object.freeze({ speed: [10, 80], alpha: [-8, 12], area: [4, 30], aspect: [4, 16], altitude: [0, 6000] });
const SPAN_EFFICIENCY = 0.85;
const STANDARD_GRAVITY = 9.80665;

// s215-c875 from docs/trainer-climb-limit-ranking.json.
const trainerArea = 0.5649852262975104;
const trainerSpan = 2.1525658666782705;
const trainerMassKg = 2.281337111469594;
export const TRAINER_WING_COMPARISON = Object.freeze({
  wing: Object.freeze({ area: trainerArea, span: trainerSpan, chord: 0.26405555555555554,
    aspect: trainerSpan ** 2 / trainerArea, altitude: 0 }),
  massKg: trainerMassKg,
  lift: trainerMassKg * STANDARD_GRAVITY,
  speeds: Object.freeze([12, 16, 20])
});
export function normalizeState(input = {}) {
  const state = { profile: Object.hasOwn(PROFILES, input.profile) ? input.profile : DEFAULTS.profile };
  for (const [key, [min, max]] of Object.entries(LIMITS)) {
    const number = Number(input[key] ?? DEFAULTS[key]);
    state[key] = Math.max(min, Math.min(max, Number.isFinite(number) ? number : DEFAULTS[key]));
  }
  if (Object.hasOwn(AIRFOIL_NAMES, input.airfoilId)) state.airfoilId = input.airfoilId;
  return state;
}
export function wingSectionName(state) {
  return state.airfoilId ? AIRFOIL_NAMES[state.airfoilId] : PROFILES[state.profile].name;
}
export function atmosphere(altitude) {
  const temperature = 288.15 - 0.0065 * altitude;
  const pressure = 101325 * (temperature / 288.15) ** (STANDARD_GRAVITY / (287.05 * 0.0065));
  const density = pressure / (287.05 * temperature);
  const soundSpeed = Math.sqrt(1.4 * 287.05 * temperature);
  const viscosity = 1.716e-5 * (temperature / 273.15) ** 1.5 * (273.15 + 110.4) / (temperature + 110.4);
  return { temperature, pressure, density, soundSpeed, viscosity };
}
export function fitAirfoilWingState(input, dataset) {
  const state = normalizeState(input);
  if (!state.airfoilId) return state;
  // Preserve the planform and altitude. Move only out-of-range conditions into the grid.
  const air = atmosphere(state.altitude);
  const reynoldsPerSpeed = air.density * Math.sqrt(state.area / state.aspect) / air.viscosity;
  const [lo, hi] = dataset.policy.demo_working_alpha_deg;
  const lowerSpeed = Math.max(LIMITS.speed[0], Math.ceil(dataset.axes.reynolds[0] / reynoldsPerSpeed));
  const upperSpeed = Math.min(LIMITS.speed[1], Math.floor(dataset.axes.reynolds.at(-1) / reynoldsPerSpeed));
  const speed = lowerSpeed <= upperSpeed ? Math.max(lowerSpeed, Math.min(upperSpeed, state.speed)) : state.speed;
  return normalizeState({ ...state, alpha: Math.max(lo, Math.min(hi, state.alpha)), speed });
}
export function calculate(input = {}, dataset = null) {
  const state = normalizeState(input);
  const profile = PROFILES[state.profile];
  const air = atmosphere(state.altitude);
  const efficiency = SPAN_EFFICIENCY;
  if (state.airfoilId) return calculateAirfoilWing(state, air, efficiency, dataset);
  const slope = 2 * Math.PI / (1 + 2 / (efficiency * state.aspect));
  const cl = slope * (state.alpha - profile.zeroLiftDeg) * Math.PI / 180;
  const cdi = cl * cl / (Math.PI * efficiency * state.aspect);
  const cd = profile.cd0 + cdi;
  const q = 0.5 * air.density * state.speed ** 2;
  const lift = q * state.area * cl;
  const drag = q * state.area * cd;
  const span = Math.sqrt(state.aspect * state.area);
  const chord = state.area / span;
  const valid = state.alpha >= -6 && state.alpha <= 10;
  return { ...state, ...air, efficiency, slope, cl, cdi, cd0: profile.cd0, cd, q, lift, drag,
    baseDrag: q * state.area * profile.cd0, inducedDrag: q * state.area * cdi,
    ratio: cl / cd, span, chord, mach: state.speed / air.soundSpeed,
    reynolds: air.density * state.speed * chord / air.viscosity, valid };
}
function airfoilWingConditions(state, air, efficiency) {
  const span = Math.sqrt(state.aspect * state.area);
  const chord = state.chord ?? state.area / span;
  const reynolds = air.density * state.speed * chord / air.viscosity;
  const q = 0.5 * air.density * state.speed ** 2;
  return { ...state, ...air, efficiency, q, span, chord, mach: state.speed / air.soundSpeed, reynolds };
}
function calculateAirfoilWing(state, air, efficiency, dataset) {
  const base = airfoilWingConditions(state, air, efficiency);
  const unavailable = reason => ({ ...base, valid: false, reason, cl: null, cd: null, cd0: null, cdi: null,
    lift: null, drag: null, ratio: null, baseDrag: null, inducedDrag: null });
  if (!dataset) return unavailable('Airfoil predictions are unavailable until the data load.');
  const [lo, hi] = dataset.policy.demo_working_alpha_deg;
  if (state.alpha < lo || state.alpha > hi) return unavailable(`Set the angle between ${lo}° and ${hi}°.`);
  const polar = wingPolar(base, state.airfoilId, dataset);
  if (!polar) {
    const minimumRe = dataset.axes.reynolds[0], maximumRe = dataset.axes.reynolds.at(-1);
    return unavailable(`Adjust speed or wing size. The section data cover Reynolds ${minimumRe.toLocaleString('en-US')}–${maximumRe.toLocaleString('en-US')}.`);
  }
  const angle = uniquePolarAngle(polar.samples, polar.wingAngle, state.alpha);
  if (angle === null) return unavailable('Try an angle closer to the middle of the section’s data range.');
  return wingLoads(base, polar.at(angle), polar.inducedFactor);
}
function wingPolar(base, airfoilId, dataset) {
  const { efficiency, aspect, reynolds } = base;
  if (reynolds < dataset.axes.reynolds[0] || reynolds > dataset.axes.reynolds.at(-1)) return null;
  // Use the section polar at the equivalent angle after accounting for induced downwash.
  const inducedFactor = Math.PI * efficiency * aspect;
  const anglePerLift = 180 / (Math.PI * inducedFactor);
  const at = alphaDeg => lookupAirfoil(dataset, airfoilId, { alphaDeg, reynolds });
  const wingAngle = sample => sample.alphaDeg + anglePerLift * sample.cl;
  const [lo, hi] = dataset.policy.demo_working_alpha_deg;
  const angles = [lo, ...dataset.axes.alpha_deg.filter(alpha => alpha > lo && alpha < hi), hi];
  return { at, wingAngle, samples: angles.map(at), inducedFactor };
}
function uniquePolarAngle(samples, valueAt, target) {
  const roots = [];
  const offsets = samples.map(sample => {
    const delta = valueAt(sample) - target;
    return Math.abs(delta) < 1e-12 ? 0 : delta;
  });
  for (const [i, offset] of offsets.entries()) {
    const sample = samples[i];
    if (offset === 0) roots.push(sample.alphaDeg);
    if (i === 0) continue;
    const previous = offsets[i - 1];
    if (previous * offset < 0) {
      const lower = samples[i - 1].alphaDeg;
      roots.push(lower + (sample.alphaDeg - lower) * previous / (previous - offset));
    }
  }
  return roots.length === 1 ? roots[0] : null;
}
function wingLoads(base, section, inducedFactor) {
  const cl = section.cl, cd0 = section.cd, cdi = cl ** 2 / inducedFactor, cd = cd0 + cdi;
  const qArea = base.q * base.area;
  return { ...base, valid: true, sourceType: section.sourceType, effectiveAlphaDeg: section.alphaDeg,
    analysisConfidence: section.analysisConfidence, warnings: section.warnings, cl, cd, cd0, cdi,
    lift: qArea * cl, drag: qArea * cd, ratio: cl / cd, baseDrag: qArea * cd0, inducedDrag: qArea * cdi };
}
export function compareWingAirfoils({ area, aspect, altitude, chord }, dataset, { lift, speeds }) {
  if (![area, aspect, lift, ...speeds].every(value => Number.isFinite(value) && value > 0) ||
      !Number.isFinite(altitude) || altitude < LIMITS.altitude[0] || altitude > LIMITS.altitude[1] ||
      (chord !== undefined && (!Number.isFinite(chord) || chord <= 0))) {
    throw new RangeError('The comparison requires positive geometry, lift and speeds, and a supported altitude.');
  }
  // Comparison wings can be smaller than the teaching simulator's geometry sliders.
  const air = atmosphere(altitude);
  const [lo, hi] = dataset.policy.demo_working_alpha_deg;
  return speeds.map(speed => {
    const base = airfoilWingConditions({ area, aspect, altitude, chord, speed }, air, SPAN_EFFICIENCY);
    const requiredCL = lift / (base.q * base.area);
    const profiles = Object.entries(AIRFOIL_NAMES).map(([airfoilId, name]) => {
      const unavailable = reason => ({ airfoilId, name, valid: false, reason });
      const polar = wingPolar(base, airfoilId, dataset);
      if (!polar) return unavailable('The airspeed and wing size are outside the section data’s Reynolds range.');
      const angle = uniquePolarAngle(polar.samples, sample => sample.cl, requiredCL);
      if (angle === null) return unavailable('No unique angle reaches the required lift within the section data.');
      const section = polar.at(angle);
      const alpha = polar.wingAngle(section);
      if (alpha < lo || alpha > hi) return unavailable('The wing angle needed for the required lift is outside the model range.');
      if (uniquePolarAngle(polar.samples, polar.wingAngle, alpha) === null) {
        return unavailable('The required wing angle has more than one estimate.');
      }
      return { ...wingLoads({ ...base, airfoilId, alpha }, section, polar.inducedFactor), name,
        comparable: !section.warnings.includes('low_model_confidence'), deltaDrag: null };
    });
    const ranked = profiles.filter(profile => profile.comparable);
    if (ranked.length >= 2) {
      const leastDrag = Math.min(...ranked.map(profile => profile.drag));
      for (const profile of ranked) profile.deltaDrag = profile.drag - leastDrag;
    }
    return { speed, profiles };
  });
}
export function curve(input, dataset) {
  return Array.from({ length: 41 }, (_, i) => calculate({ ...input, alpha: -8 + i * 0.5 }, dataset));
}
export function sectionPoints(profileId, count = 70) {
  const profile = PROFILES[profileId] || PROFILES.cambered;
  const upper = [], lower = [];
  for (let i = 0; i <= count; i++) {
    const x = (1 - Math.cos(Math.PI * i / count)) / 2;
    const { camber: m, position: p, thickness: t } = profile;
    const yt = 5 * t * (0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4);
    const yc = x < p ? m / p ** 2 * (2 * p * x - x ** 2) : m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * x - x ** 2);
    const dy = x < p ? 2 * m / p ** 2 * (p - x) : 2 * m / (1 - p) ** 2 * (p - x);
    const theta = Math.atan(dy);
    upper.push([x - yt * Math.sin(theta), yc + yt * Math.cos(theta)]);
    lower.push([x + yt * Math.sin(theta), yc - yt * Math.cos(theta)]);
  }
  return [...upper, ...lower.reverse()];
}
export function modelInsight(result, baseline, dataset) {
  if (result.reason) return result.reason;
  if (!result.valid) return 'This angle is outside the teaching model’s −6° to 10° working range. Values are extrapolated; flow separation and stall are not predicted. Return to the working range before comparing performance.';
  if (baseline) {
    const before = calculate(baseline.state || baseline, dataset);
    if (before.cd === null) return 'The pinned baseline needs supported airfoil conditions before it can be compared.';
    const liftChange = result.lift - before.lift;
    const dragChange = result.drag - before.drag;
    return `Relative to your baseline, lift changes by ${signed(liftChange)} N and drag by ${signed(dragChange)} N. Change one input at a time to isolate its effect. These values come directly from the teaching model.`;
  }
  if (result.cl < 0) return 'The model predicts negative lift at this angle. Increase the angle of attack toward the section’s zero-lift angle to see lift change sign. Negative lift is a direction, not a calculation error.';
  return `At ${result.speed.toFixed(0)} m/s, this wing produces ${Math.round(result.lift).toLocaleString('en-US')} N of lift. Induced drag accounts for ${Math.round(result.cdi / result.cd * 100)}% of modeled drag. Pin a baseline, then change one input to explore the tradeoff.`;
}
function signed(value) { return `${value >= 0 ? '+' : '−'}${Math.abs(value).toFixed(0)}`; }
export function sanitizeRun(run) {
  if (!run || typeof run !== 'object' || typeof run.id !== 'string' || !/^[a-zA-Z0-9_-]{1,80}$/.test(run.id) || !run.state || !Number.isFinite(Date.parse(run.createdAt))) return null;
  return { id: run.id, title: String(run.title || 'Untitled run').slice(0, 80), createdAt: new Date(run.createdAt).toISOString(), state: normalizeState(run.state) };
}
export function csvCell(value) {
  let string = String(value);
  if (/^[=+@\t\r]/.test(string) || /^-\D/.test(string)) string = `'${string}`;
  return `"${string.replaceAll('"', '""')}"`;
}
export function runsCSV(runs, dataset) {
  const headings = ['Run', 'Recorded UTC', 'Profile', 'Speed (m/s)', 'Angle (deg)', 'Area (m2)', 'Aspect ratio', 'Altitude (m)', 'Lift (N)', 'Drag (N)', 'L/D', 'CL', 'CD', 'Within model range'];
  const rows = runs.map(run => {
    const r = calculate(run.state, dataset);
    return [run.title, run.createdAt, wingSectionName(r), r.speed, r.alpha, r.area, r.aspect, r.altitude,
      r.lift?.toFixed(3) ?? '', r.drag?.toFixed(3) ?? '', r.ratio?.toFixed(3) ?? '', r.cl?.toFixed(5) ?? '', r.cd?.toFixed(5) ?? '', r.valid];
  });
  return [headings, ...rows].map(row => row.map(csvCell).join(',')).join('\r\n');
}
