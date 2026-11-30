import { calculate, LIMITS } from './physics.js';

export function wingDragExperiments(current, dataset) {
  if (!current.valid) return [];

  const [minAspect, maxAspect] = LIMITS.aspect;
  const [minSpeed, maxSpeed] = LIMITS.speed;
  const options = [
    { id: 'A', key: 'aspect', label: 'aspect ratio', unit: ':1', value: current.aspect > minAspect
      ? Math.max(minAspect, Math.round(current.aspect) / 2) : Math.min(maxAspect, current.aspect * 2) },
    { id: 'B', key: 'speed', label: 'airspeed', unit: ' m/s', value: current.speed >= minSpeed + 10
      ? Math.round(current.speed - 10) : Math.min(maxSpeed, Math.round(current.speed + 10)) },
    { id: 'C', key: 'alpha', label: 'angle of attack', unit: '°', value:
      Math.round(2 * (current.alpha + (current.alpha < 8 ? 2 : -2))) / 2 },
  ];
  return options.flatMap(({ id, key, label, unit, value }) => {
    const trial = calculate({ ...current, [key]: value }, dataset);
    if (!trial.valid || trial[key] === current[key]) return [];
    return [{ id, label, from: `${current[key]}${unit}`, to: `${trial[key]}${unit}`,
      inducedDrag: [current.inducedDrag, trial.inducedDrag], totalDrag: [current.drag, trial.drag] }];
  });
}

export function selectedWingDragExperiment(experiments, text) {
  const choice = text.trim().match(/^(?:option\s+)?([A-C])[.)]?$/i)?.[1]?.toUpperCase();
  return experiments.find(experiment => experiment.id === choice);
}

export function wingDragExperimentText({ label, from, to, inducedDrag, totalDrag }) {
  const trend = ([before, after]) => {
    const roundedBefore = Number(before.toFixed(2));
    const roundedAfter = Number(after.toFixed(2));
    if (roundedBefore === roundedAfter) return `stays at ${before.toFixed(2)} N at this precision`;
    const direction = roundedAfter > roundedBefore ? 'rises' : 'falls';
    return `${direction} from ${before.toFixed(2)} N to ${after.toFixed(2)} N`;
  };
  return `Change ${label} from ${from} to ${to}. Keep the other inputs fixed.\nModel estimate: induced drag ${trend(inducedDrag)}. Total drag ${trend(totalDrag)}.`;
}
