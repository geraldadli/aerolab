const smoothstep = value => {
  const t = Math.max(0, Math.min(1, value));
  return t * t * (3 - 2 * t);
};

function atAirspeed(curve, speedMs, diameter) {
  const j = speedMs / (curve.rpm / 60 * diameter);
  const points = curve.points;
  if (j < points[0][0] || j > points.at(-1)[0]) return null;
  let lo = 0, hi = points.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (points[mid][0] > j) hi = mid;
    else lo = mid;
  }
  const [a, ct, cp] = points[lo], [b, nextCt, nextCp] = points[hi];
  const f = (j - a) / (b - a);
  return {rpm: curve.rpm, ct: ct + f * (nextCt - ct), cp: cp + f * (nextCp - cp)};
}

// Find the positive-thrust operating point for the actual shaft power.
// Interpolation stays inside the airspeed support of both adjacent RPM curves.
function solve(curves, speedMs, shaftW, density, diameter) {
  const k = density * diameter ** 5;
  const power = (rpm, cp) => cp * k * (rpm / 60) ** 3;
  let lower = null;
  for (const curve of curves) {
    const upper = atAirspeed(curve, speedMs, diameter);
    if (!upper) {
      lower = null;
      continue;
    }
    const upperW = power(upper.rpm, upper.cp);
    const lowerW = lower && power(lower.rpm, lower.cp);
    if (lower && lowerW <= shaftW && upperW >= shaftW) {
      let lo = 0, hi = 1;
      const span = upper.rpm - lower.rpm;
      for (let iteration = 0; iteration < 30; iteration++) {
        const f = (lo + hi) / 2;
        if (power(lower.rpm + f * span, lower.cp + f * (upper.cp - lower.cp)) >= shaftW) hi = f;
        else lo = f;
      }
      const f = (lo + hi) / 2;
      const rpm = lower.rpm + f * span;
      const ct = lower.ct + f * (upper.ct - lower.ct);
      return {rpm, thrustN: ct * density * (rpm / 60) ** 2 * diameter ** 4, lowerW, upperW};
    }
    lower = upper;
  }
  return null;
}

export function forwardPropellerPoint(maps, speedMs, shaftW, density, diameter) {
  const weight = smoothstep((speedMs - 9.5) / 1.25);
  if (!weight || shaftW <= 0) return null;
  const apc = solve(maps.apc, speedMs, shaftW, density, diameter);
  if (!apc) return null;
  const [lower, upper] = maps.uiuc;
  const firstSpeed = Math.max(lower.points[0][0] * lower.rpm, upper.points[0][0] * upper.rpm) * diameter / 60;
  const lastSpeed = Math.min(lower.points.at(-1)[0] * lower.rpm, upper.points.at(-1)[0] * upper.rpm) * diameter / 60;
  const measured = solve(maps.uiuc, speedMs, shaftW, density, diameter);
  const measuredWeight = measured ? smoothstep(Math.min(speedMs - firstSpeed, lastSpeed - speedMs) / .35) *
    smoothstep(Math.min(shaftW - measured.lowerW, measured.upperW - shaftW) / 10) : 0;
  return {
    weight, measuredWeight,
    rpm: apc.rpm + measuredWeight * ((measured?.rpm ?? apc.rpm) - apc.rpm),
    thrustN: apc.thrustN + measuredWeight * ((measured?.thrustN ?? apc.thrustN) - apc.thrustN),
  };
}
