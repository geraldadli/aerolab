import {freeze,vector} from './ground-math.js';

export const GUST_WIND_VERSION = 'trainer-temporal-cosine-gust-1';

export function createGustWind(input) {
  if (!input || typeof input !== 'object' ||
      Object.keys(input).some(key => !['startS', 'durationS', 'peakWorldMs'].includes(key))) {
    throw new TypeError('Specify gust startS, durationS and peakWorldMs.');
  }
  const {startS, durationS} = input;
  const endS = startS + durationS;
  if (!Number.isFinite(startS) || startS < 0 || !Number.isFinite(durationS) ||
      durationS <= 0 || !Number.isFinite(endS) || endS <= startS) {
    throw new RangeError('Gust start and positive duration must define a finite time interval.');
  }
  const peakWorldMs = vector(input.peakWorldMs, 'Gust peak wind');
  return freeze({version: GUST_WIND_VERSION, startS, durationS, endS, peakWorldMs});
}

export function windDuringGust(base, gust, timeS) {
  if (!gust || timeS <= gust.startS || timeS >= gust.endS ||
      gust.peakWorldMs.every(component => component === 0)) return base;
  const fraction = (timeS - gust.startS) / gust.durationS;
  const pulse = .5 * (1 - Math.cos(2 * Math.PI * fraction));
  if (pulse === 0) return base;
  const windWorldMs = base.windWorldMs.map((component, index) => component + gust.peakWorldMs[index] * pulse);
  return {...base, windWorldMs};
}
