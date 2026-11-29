import assert from 'node:assert/strict';

function airSample(air) {
  const { airspeedMs, calibrationWeight, regime, calibrationReason, measuredValidation } = air;
  assert.ok(Number.isFinite(airspeedMs) && Number.isFinite(calibrationWeight));
  assert.equal(measuredValidation, false);
  return { airspeedMs, alphaDeg: air.conditions?.alphaDeg ?? null, betaDeg: air.conditions?.betaDeg ?? null,
    reynolds: air.conditions?.reynolds ?? 0, calibrationWeight, regime, calibrationReason, measuredValidation };
}

export function airflowSamples(trace, rotationTimeS) {
  const phases = { accelerate: 'ground-roll', rotate: 'rotation', airborne: 'liftoff', climb: 'climb' };
  return trace.map(({ timeS, phase, air }) => {
    // The command is issued at the last sample originally recorded as accelerate.
    const name = phase === 'accelerate' && timeS === rotationTimeS ? 'rotation' : phases[phase];
    assert.ok(name, `Unexpected replay phase ${phase}`);
    return { timeS, phase: name, ...airSample(air) };
  });
}

export function probeAirflowBoundaries({ limits, chordM, environment, evaluate }) {
  const [firstRe] = limits.reynolds;
  const fullRe = firstRe + 1000;
  const rePerMs = environment.densityKgM3 * chordM / environment.dynamicViscosityPaS;
  const reynoldsProbes = [firstRe - 1, firstRe, firstRe + 1, fullRe - 1, fullRe, fullRe + 1].map(target => {
    const sample = airSample(evaluate([target / rePerMs, 0, 0]));
    assert.ok(Math.abs(sample.reynolds - target) < 1e-8);
    if (target <= firstRe) assert.ok(sample.calibrationWeight < 1e-15);
    else if (target < fullRe) assert.ok(sample.calibrationWeight > 0 && sample.calibrationWeight < 1);
    else assert.equal(sample.calibrationWeight, 1);
    return { target, ...sample };
  });

  const radToDeg = 180 / Math.PI;
  const sideslipBlendWidth = (limits.betaDeg[1] - limits.betaDeg[0]) * 0.1;
  const sideslipProbes = limits.betaDeg.flatMap(edge => {
    const inward = -Math.sign(edge);
    const fullEdge = edge + inward * sideslipBlendWidth;
    return [fullEdge + inward * 0.01, fullEdge, fullEdge - inward * 0.01,
      edge + inward * 0.01, edge, edge - inward * 0.01].map((target, index) => {
      const sample = airSample(evaluate([2.2, 2.2 * Math.tan(target / radToDeg), 0]));
      assert.ok(Math.abs(sample.betaDeg - target) < 1e-12);
      assert.ok(sample.reynolds > fullRe);
      if (index < 2) assert.equal(sample.calibrationWeight, 1);
      else {
        assert.match(sample.calibrationReason, /^betaDeg boundary/);
        if (index < 4) assert.ok(sample.calibrationWeight > 0 && sample.calibrationWeight < 1);
        else assert.equal(sample.calibrationWeight, 0);
      }
      return { target, ...sample };
    });
  });
  const angleProbes = limits.alphaDeg.flatMap((edge, index) => {
    const inward = index === 0 ? 0.01 : -0.01;
    return [edge + inward, edge, edge - inward].map((target, position) => {
      const evaluateAngle = () => evaluate([12, 0, 12 * Math.tan(target / radToDeg)]);
      if (position < 2) {
        const sample = airSample(evaluateAngle());
        assert.ok(Math.abs(sample.alphaDeg - target) < 1e-12);
        assert.equal(sample.calibrationWeight, 1);
        return { target, accepted: true, ...sample };
      }
      try {
        evaluateAngle();
      } catch (error) {
        assert.ok(error instanceof RangeError);
        assert.match(error.message, /^alphaDeg .* outside supported/);
        return { target, accepted: false, reason: error.message };
      }
      throw new Error(`Out-of-table angle ${target}° was accepted.`);
    });
  });
  return { reynolds: reynoldsProbes, sideslip: sideslipProbes, angleOfAttack: angleProbes };
}
