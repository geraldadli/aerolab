// Model-to-model calibration, not measured aerodynamic validation.
import {airRelativeVelocityBody} from './rigid-body.js';
import {lookupTrainerCoefficients,trainerAerodynamicLoads} from './trainer-3d.js';
import {createLowSpeedAir,lowSpeedAirLoads} from './low-speed-air.js';
import {positive,freeze,add,scale,dot} from './ground-math.js';
export const CALIBRATED_AIR_VERSION='trainer-calibrated-air-1';
const known=new WeakSet(),axes=['reynolds','alphaDeg','elevatorDeg'];
const parameters=['betaDeg','aileronDeg','rudderDeg','pHat','qHat','rHat'];
const smooth=t=>{t=Math.max(0,Math.min(1,t));return t*t*(3-2*t);};
function same(a,b,name){if(JSON.stringify(a)!==JSON.stringify(b))throw new TypeError(`Inconsistent ${name}.`);}
export function createCalibratedAir(trainer,input){
  const fallback=createLowSpeedAir(trainer),base=trainer.data;
  if(input?.schemaVersion!==1||input.id!=='trainer-low-re-v1')throw new TypeError('Invalid low-Re dataset.');
  for(const k of ['fields','terms','scales','model','verificationGates'])same(input[k],base[k],k);
  const limits={...base.limits,reynolds:[20000,100000]};delete limits.airspeedMs;
  for(const [key,value] of Object.entries(limits))same(input.limits?.[key],value,key);
  if(input.provenance?.aerosandboxVersion!=='4.2.10'||!input.provenance.sourceSha256)throw new TypeError('Missing pinned low-Re provenance.');
  for(const key of axes){
    const a=input.axes?.[key];
    if(!Array.isArray(a)||a.length<2||!Array.from(a).every((v,i)=>Number.isFinite(v)&&(!i||v>a[i-1])))throw new TypeError('Invalid low-Re axis.');
    same([a[0],a.at(-1)],limits[key],`${key} endpoints`);
  }
  const shape=axes.map(k=>input.axes[k].length).concat(base.terms.length,6);
  function check(node,depth=0){
    if(depth===shape.length){if(!Number.isFinite(node))throw new TypeError('Nonfinite low-Re coefficient.');return;}
    if(!Array.isArray(node)||node.length!==shape[depth])throw new TypeError('Invalid low-Re data shape.');
    for(let i=0;i<node.length;i++)check(node[i],depth+1);
  }
  check(input.coefficients);
  const model=freeze({version:CALIBRATED_AIR_VERSION,trainer,fallback,data:structuredClone(input)});known.add(model);return model;
}
function requireModel(model){if(!known.has(model))throw new TypeError('Use createCalibratedAir.');}
export function lookupLowReCoefficients(model,point){
  requireModel(model);const d=model.data;
  for(const key of [...axes,...parameters]){
    const v=point?.[key],[lo,hi]=d.limits[key];if(!Number.isFinite(v)||v<lo||v>hi)throw new RangeError(`Low-Re ${key} outside [${lo}, ${hi}].`);
  }
  const indices=axes.map(k=>{
    const a=d.axes[k];let i=0;while(i<a.length-2&&point[k]>a[i+1])i++;
    const f=k==='reynolds'?Math.log:x=>x;return [i,(f(point[k])-f(a[i]))/(f(a[i+1])-f(a[i]))];
  });
  const mono=d.terms.map(t=>t.reduce((v,k)=>v*point[k]/d.scales[k],1)),out=Array(6).fill(0);
  for(let r=0;r<2;r++)for(let a=0;a<2;a++)for(let e=0;e<2;e++){
    const sides=[r,a,e],weight=sides.reduce((v,b,i)=>v*(b?indices[i][1]:1-indices[i][1]),1);
    const node=d.coefficients[indices[0][0]+r][indices[1][0]+a][indices[2][0]+e];
    for(let t=0;t<mono.length;t++)for(let i=0;i<6;i++)out[i]+=weight*mono[t]*node[t][i];
  }
  if(!out.every(Number.isFinite))throw new RangeError('Nonfinite low-Re interpolation.');return out;
}
export function calibratedAirLoads(model,state,environment,controls){
  requireModel(model);
  const rho=positive(environment?.densityKgM3,'Density'),mu=positive(environment?.dynamicViscosityPaS,'Viscosity');
  const v=airRelativeVelocityBody(state,environment.windWorldMs),speed=Math.hypot(...v),m=model.trainer.data.model;
  if(speed>30)throw new RangeError('Calibrated airspeed exceeds 30 m/s.');
  for(const key of ['elevatorDeg','aileronDeg','rudderDeg']){
    const [lo,hi]=model.data.limits[key],value=controls?.[key];if(!Number.isFinite(value)||value<lo||value>hi)throw new RangeError(`Invalid ${key}.`);
  }
  if(speed>=10)return {...trainerAerodynamicLoads(model.trainer,state,environment,controls),calibrationWeight:1,
    regime:'aerosandbox-calibrated',calibrationReason:null,measuredValidation:false,modelVersion:model.version};
  let point,weight=0,reason='zero or very low Reynolds number';
  const re=rho*speed*m.chordM/mu;
  if(speed>0){
    point={reynolds:re,alphaDeg:Math.atan2(v[2],v[0])*180/Math.PI,betaDeg:Math.atan2(v[1],Math.hypot(v[0],v[2]))*180/Math.PI,
      ...Object.fromEntries(['elevatorDeg','aileronDeg','rudderDeg'].map(k=>[k,controls[k]])),
      pHat:state.angularVelocityBodyRadS[0]*m.spanM/(2*speed),qHat:state.angularVelocityBodyRadS[1]*m.chordM/(2*speed),rHat:state.angularVelocityBodyRadS[2]*m.spanM/(2*speed)};
    weight=smooth((re-20000)/1000);reason=weight<1?'low-Re transition':null;
    // Only low-speed operation may use the declared all-angle approximation.
    // Fade before the data boundary, never clamp an input into the table.
    for(const key of ['alphaDeg','betaDeg','pHat','qHat','rHat']){
      const [lo,hi]=model.data.limits[key],x=point[key];
      if(speed>8&&(x<lo||x>hi))throw new RangeError(`Calibrated ${key} outside supported range.`);
      const margin=(hi-lo)*.1,w=smooth(Math.min(x-lo,hi-x)/margin);
      if(w<weight){weight=w;reason=`${key} boundary / outside calibrated envelope`;}
    }
    if(v[0]<=0){weight=0;reason='reverse or sideways airflow';}
    if(re>800000)throw new RangeError('Reynolds number above supported model range.');
  }
  if(speed>8&&re<100000)throw new RangeError('Above 8 m/s retain stage 1C minimum Reynolds number.');
  let calibrated;
  if(weight>0){
    const c=re<100000?lookupLowReCoefficients(model,point):lookupTrainerCoefficients(model.trainer,point),qS=.5*rho*speed*speed*m.wingAreaM2;
    const forceBodyN=c.slice(0,3).map(x=>x*qS),momentBodyNm=c.slice(3).map((x,i)=>x*qS*(i===1?m.chordM:m.spanM));
    if(-dot(forceBodyN,v)/speed<0)throw new RangeError('Negative aerodynamic drag in calibrated model.');
    calibrated={forceBodyN,momentBodyNm,coefficients:c};
  }
  let force,moment;
  if(weight===1){force=calibrated.forceBodyN;moment=calibrated.momentBodyNm;}
  else{
    const assumed=lowSpeedAirLoads(model.fallback,state,environment,controls);
    force=calibrated?add(scale(assumed.forceBodyN,1-weight),scale(calibrated.forceBodyN,weight)):assumed.forceBodyN;
    moment=calibrated?add(scale(assumed.momentBodyNm,1-weight),scale(calibrated.momentBodyNm,weight)):assumed.momentBodyNm;
  }
  if(![...force,...moment].every(Number.isFinite))throw new RangeError('Nonfinite calibrated air load.');
  // The original fallback itself blends to AeroSandbox over 8–10 m/s. Account
  // for that contribution so both angle and speed transitions stay continuous.
  const totalWeight=weight+(1-weight)*smooth((speed-8)/2);
  return {forceBodyN:force,momentBodyNm:moment,airspeedMs:speed,conditions:point??null,calibrationWeight:totalWeight,
    regime:totalWeight===1?'aerosandbox-calibrated':totalWeight===0?'assumed-outside-calibration':'partly-calibrated',
    calibrationReason:totalWeight===1?null:reason,measuredValidation:false,modelVersion:model.version};
}
