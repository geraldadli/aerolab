import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { DEFAULTS, PROFILES, normalizeState, atmosphere, calculate, sectionPoints, sanitizeRun, runsCSV, fitAirfoilWingState, compareWingAirfoils, TRAINER_WING_COMPARISON } from '../dist/physics.js';
import { wingDragExperiments, selectedWingDragExperiment, wingDragExperimentText } from '../dist/wing-experiments.js';
const near = (actual, expected, tolerance = 1e-8) => assert.ok(Math.abs(actual - expected) < tolerance, `${actual} should be near ${expected}`);
test('standard sea-level air is about 1.225 kg/m³ and gets thinner at altitude', () => {
  near(atmosphere(0).density, 1.225, 0.001); assert.ok(atmosphere(6000).density < atmosphere(0).density);
});
test('doubling airspeed quadruples both forces and leaves the coefficients unchanged', () => {
  const a = calculate({ ...DEFAULTS, speed: 20 }), b = calculate({ ...DEFAULTS, speed: 40 });
  near(b.lift / a.lift, 4); near(b.drag / a.drag, 4); near(a.cl, b.cl); near(a.ratio, b.ratio);
});
test('doubling area at fixed aspect ratio doubles forces', () => {
  const a = calculate({ ...DEFAULTS, area: 10 }), b = calculate({ ...DEFAULTS, area: 20 });
  near(b.lift / a.lift, 2); near(b.drag / a.drag, 2);
});
test('symmetric section gives zero lift and zero induced drag at zero angle', () => {
  const r = calculate({ ...DEFAULTS, profile: 'symmetric', alpha: 0 });
  near(r.lift, 0); near(r.cdi, 0); assert.ok(r.drag > 0); near(r.cd, r.cd0);
});
test('each section has zero lift at its assumed zero-lift angle', () => {
  for (const [profile, values] of Object.entries(PROFILES)) near(calculate({ profile, alpha: values.zeroLiftDeg }).cl, 0);
});
test('negative lift still produces nonnegative drag', () => {
  const r = calculate({ ...DEFAULTS, profile: 'symmetric', alpha: -4 }); assert.ok(r.lift < 0); assert.ok(r.drag > 0); assert.ok(r.inducedDrag > 0);
});
test('altitude changes forces through density; validity rejects extrapolated angles', () => {
  const a = calculate(DEFAULTS), b = calculate({ ...DEFAULTS, altitude: 6000 });
  near(b.lift / a.lift, b.density / a.density); assert.equal(calculate({ alpha: 12 }).valid, false); assert.equal(calculate({ alpha: 10 }).valid, true);
});
test('corrupt inputs are bounded and geometric quantities remain finite', () => {
  const r = calculate({ speed: NaN, alpha: Infinity, area: -20, aspect: 'bad', altitude: 50000, profile: '__proto__' });
  assert.equal(r.area, 4); assert.equal(r.altitude, 6000); assert.equal(r.profile, DEFAULTS.profile);
  for (const value of Object.values(r).filter(value => typeof value === 'number')) assert.ok(Number.isFinite(value));
  near(r.span ** 2 / r.area, r.aspect);
});
test('airfoil contours are finite and close at the trailing edge', () => {
  for (const profile of Object.keys(PROFILES)) { const points = sectionPoints(profile); assert.ok(points.every(point => point.every(Number.isFinite))); near(points[0][0], points.at(-1)[0]); near(points[0][1], points.at(-1)[1]); }
});
test('saved-run validation rejects invalid IDs and dates', () => {
  assert.equal(sanitizeRun({ id: '../evil', createdAt: '2026-11-16', state: {} }), null);
  assert.equal(sanitizeRun({ id: 'ok', createdAt: 'bad', state: {} }), null);
  assert.deepEqual(sanitizeRun({ id: 'ok', createdAt: '2026-11-16', state: {} }).state, DEFAULTS);
});
test('CSV escapes quotes and spreadsheet formulas in titles', () => {
  const csv = runsCSV([{ title: '=HYPERLINK("x")', createdAt: '2026-11-16', state: DEFAULTS }]);
  assert.ok(csv.includes('"\'=HYPERLINK(""x"")"')); assert.ok(csv.includes('Within model range'));
});

const testPolars = {
  axes: { alpha_deg: [-6, 0, 10], reynolds: [60_000, 2_000_000] },
  policy: { demo_working_alpha_deg: [-6, 10], confidence_warning_threshold: .8 },
  airfoils: ['e387', 'clarky', 'sd7037'].map((id, index) => ({
    id, name: id,
    polars: [0, 1].map(re => ({
      rows: [-6, 0, 10].map(alpha => [alpha, .1 * alpha + .2 * index, .02 - .005 * re + .001 * index, 0, .9, .5, .5])
    }))
  }))
};

test('wing suggestion shows the solver’s drag increase from aspect ratio 8 to 4', () => {
  const current = calculate(DEFAULTS);
  const trial = calculate({ ...DEFAULTS, aspect: 4 });
  const options = wingDragExperiments(current);
  const selected = selectedWingDragExperiment(options, 'A');
  assert.deepEqual(selected.inducedDrag, [current.inducedDrag, trial.inducedDrag]);
  assert.deepEqual(selected.totalDrag, [current.drag, trial.drag]);
  assert.match(wingDragExperimentText(selected), /8:1 to 4:1.*\nModel estimate: induced drag rises from 145\.27 N to 192\.90 N\. Total drag rises from 268\.75 N to 316\.38 N\./);
  assert.equal(selectedWingDragExperiment(options, 'A. Induced drag decreases.'), undefined);
});

test('wing suggestion uses transferred airfoil data and skips unsupported trials', () => {
  const input = { ...DEFAULTS, airfoilId: 'clarky', speed: 20 };
  const current = calculate(input, testPolars);
  const aspectTrial = calculate({ ...input, aspect: 4 }, testPolars);
  assert.equal(current.valid, true);
  assert.equal(aspectTrial.valid, false);
  const options = wingDragExperiments(current, testPolars);
  assert.deepEqual(options.map(option => option.id), ['B', 'C']);
  assert.equal(selectedWingDragExperiment(options, 'A'), undefined);
  const slower = calculate({ ...input, speed: 10 }, testPolars);
  assert.deepEqual(selectedWingDragExperiment(options, 'B').inducedDrag, [current.inducedDrag, slower.inducedDrag]);
  assert.deepEqual(wingDragExperiments(calculate({ ...DEFAULTS, alpha: 12 })), []);
});
test('transferred foil uses its polar and downwash to recalculate wing lift and drag', () => {
  const input = { ...DEFAULTS, airfoilId: 'clarky', speed: 18 };
  const wing = calculate(input, testPolars);
  assert.equal(wing.valid, true);
  assert.equal(wing.sourceType, 'neuralfoil_prediction');
  near(wing.cl, .1 * wing.effectiveAlphaDeg + .2);
  near(wing.effectiveAlphaDeg + wing.cl * 180 / (Math.PI ** 2 * wing.efficiency * wing.aspect), input.alpha);
  near(wing.cd, wing.cd0 + wing.cdi);
  assert.notEqual(wing.lift, calculate({ ...input, airfoilId: 'e387' }, testPolars).lift);
  assert.notEqual(wing.cd0, calculate({ ...input, speed: 15 }, testPolars).cd0);
});
test('transfer keeps geometry, fits unsupported initial inputs, and withholds unavailable results', () => {
  const input = { ...DEFAULTS, airfoilId: 'e387', alpha: 12 };
  const fitted = fitAirfoilWingState(input, testPolars);
  assert.equal(fitted.area, input.area);
  assert.equal(fitted.aspect, input.aspect);
  assert.equal(fitted.altitude, input.altitude);
  assert.ok(fitted.speed < input.speed);
  assert.equal(fitted.alpha, 10);
  assert.equal(calculate(fitted, testPolars).valid, true);
  assert.equal(calculate({ ...fitted, speed: 80 }, testPolars).lift, null);
  assert.equal(calculate(fitted).lift, null);
  assert.equal(normalizeState({ airfoilId: '__proto__' }).airfoilId, undefined);
  const run = sanitizeRun({ id: 'transfer', title: 'Imported wing', createdAt: '2026-11-23', state: fitted });
  assert.equal(run.state.airfoilId, 'e387');
  assert.match(runsCSV([run], testPolars), /"E387"/);
});

test('airfoil comparison matches the same lift and induced drag at each speed', () => {
  const lift = 800, speeds = [12, 16, 20];
  const comparison = compareWingAirfoils(DEFAULTS, testPolars, { lift, speeds });
  assert.deepEqual(comparison.map(row => row.speed), speeds);
  for (const { speed, profiles } of comparison) {
    assert.deepEqual(profiles.map(p => p.airfoilId), ['e387', 'sd7037', 'clarky']);
    assert.equal(profiles[0].deltaDrag, 0);
    assert.equal(new Set(profiles.map(p => p.alpha)).size, 3);
    for (const profile of profiles) {
      assert.equal(profile.valid, true);
      near(profile.lift, lift);
      near(profile.inducedDrag, profiles[0].inducedDrag);
      near(profile.drag, calculate({ ...DEFAULTS, airfoilId: profile.airfoilId, speed, alpha: profile.alpha }, testPolars).drag);
      near(profile.deltaDrag, profile.drag - profiles[0].drag);
    }
  }
});

test('trainer preset uses the ranked design geometry and mass without applying teaching slider limits', () => {
  const ranking = JSON.parse(readFileSync(new URL('../docs/trainer-climb-limit-ranking.json', import.meta.url), 'utf8'));
  const { model } = ranking.candidates.find(candidate => candidate.id === 's215-c875');
  const preset = TRAINER_WING_COMPARISON;
  assert.equal(preset.wing.area, model.wingAreaM2);
  assert.equal(preset.wing.span, model.spanM);
  assert.equal(preset.wing.chord, model.chordM);
  assert.equal(preset.wing.aspect, model.spanM ** 2 / model.wingAreaM2);
  assert.equal(preset.massKg, model.massProperties.massKg);
  assert.equal(preset.lift, model.massProperties.massKg * 9.80665);
  const result = compareWingAirfoils(preset.wing, testPolars, preset);
  assert.deepEqual(result.map(row => row.speed), [12, 16, 20]);
  for (const { speed, profiles } of result) {
    for (const profile of profiles) {
      assert.ok(profile.valid);
      assert.equal(profile.area, model.wingAreaM2);
      near(profile.span, model.spanM);
      near(profile.reynolds, profile.density * speed * model.chordM / profile.viscosity);
      near(profile.lift, preset.lift);
    }
  }
});

test('airfoil comparison withholds unsupported and ambiguous estimates and does not rank low confidence', () => {
  const dataset = structuredClone(testPolars);
  for (const polar of dataset.airfoils[0].polars) {
    for (const row of polar.rows) row[4] = .6;
  }
  const [usable, unsupportedSpeed] = compareWingAirfoils(DEFAULTS, dataset, { lift: 800, speeds: [16, 80] });
  assert.equal(usable.profiles[0].valid, true);
  assert.equal(usable.profiles[0].comparable, false);
  assert.equal(usable.profiles[0].deltaDrag, null);
  assert.equal(usable.profiles[2].deltaDrag, 0);
  assert.ok(unsupportedSpeed.profiles.every(p => !p.valid && /Reynolds/.test(p.reason) && p.drag === undefined));
  const [unsupportedLift] = compareWingAirfoils(DEFAULTS, dataset, { lift: 1e6, speeds: [16] });
  assert.ok(unsupportedLift.profiles.every(p => !p.valid && p.drag === undefined));
  const [outsideWingAngle] = compareWingAirfoils(DEFAULTS, dataset, { lift: 1400, speeds: [12] });
  assert.ok(outsideWingAngle.profiles.some(p => !p.valid && /wing angle/.test(p.reason)));

  for (const polar of dataset.airfoils[0].polars) polar.rows.at(-1)[1] = .1;
  const [ambiguousLift] = compareWingAirfoils(DEFAULTS, dataset, { lift: 400, speeds: [16] });
  assert.equal(ambiguousLift.profiles[0].valid, false);
  assert.match(ambiguousLift.profiles[0].reason, /No unique angle/);
});
