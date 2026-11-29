// Shared SI vector helpers for the stage 1D development modules.
export const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
export const add=(a,b)=>a.map((x,i)=>x+b[i]);
export const scale=(a,k)=>a.map(x=>x*k);
export const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
export function vector(v,name){if(!Array.isArray(v)||v.length!==3||!Array.from(v).every(Number.isFinite))throw new TypeError(`${name}: three finite values required.`);return [...v];}
export function positive(v,name){if(!Number.isFinite(v)||v<=0)throw new RangeError(`${name} must be positive.`);return v;}
export function finite(v,name){if(!Number.isFinite(v))throw new TypeError(`${name} must be finite.`);return v;}
export function freeze(o){if(o&&typeof o==='object'&&!Object.isFrozen(o)){Object.values(o).forEach(freeze);Object.freeze(o);}return o;}
