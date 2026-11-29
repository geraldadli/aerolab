import {freeze} from './ground-math.js';
export const CLIMB_CROSSWIND_VERSION='trainer-steady-climb-crosswind-1';
export function steadyClimbEnvironment(base,crosswindMs=0){
  if(!Number.isFinite(crosswindMs)||Math.abs(crosswindMs)>.5)throw new RangeError('First climb crosswind experiment is limited to [-0.5, 0.5] m/s.');
  if(!base||base.windWorldMs?.some(v=>v!==0)||base.windWorldMs?.length!==3)throw new RangeError('A calm base environment is required.');
  // Preserve the exact calm path; positive wind is air moving to world right.
  return crosswindMs===0?base:freeze({...base,windWorldMs:[0,crosswindMs,0]});
}
