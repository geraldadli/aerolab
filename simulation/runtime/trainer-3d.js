// Bounded aerodynamic adapter for the stage 1C empty trainer, not a takeoff solver.
import {createRigidBody,combineMassProperties,airRelativeVelocityBody} from './rigid-body.js';
export const TRAINER_3D_VERSION='trainer-3d-adapter-1';
const fields=['CX_body','CY_body','CZ_body','Cl_body','Cm_body','Cn_body'];
const perturbations=['betaDeg','aileronDeg','rudderDeg','pHat','qHat','rHat'];
const axesNames=['reynolds','alphaDeg','elevatorDeg'];
const pairs=perturbations.flatMap((k,i)=>perturbations.slice(i+1).map(j=>[k,j]));
const terms=[[],...[1,2,3,4].flatMap(n=>perturbations.map(k=>Array(n).fill(k))),
  ...pairs,...pairs.map(([a,b])=>[a,a,b]),...pairs.map(([a,b])=>[a,b,b]),...pairs.map(([a,b])=>[a,a,b,b])];
const limits={reynolds:[100000,800000],alphaDeg:[-4,8],elevatorDeg:[-12,5],betaDeg:[-3,3],aileronDeg:[-4,4],rudderDeg:[-4,4],pHat:[-.01,.01],qHat:[-.003,.003],rHat:[-.01,.01],airspeedMs:[8,30]};
const known=new WeakSet();
function finiteVector(v,name){if(!Array.isArray(v)||v.length!==3||!Array.from(v).every(Number.isFinite))throw new TypeError(`${name} needs three finite numbers.`);return [...v];}
function positive(v,name){if(!Number.isFinite(v)||v<=0)throw new RangeError(`${name} must be positive and finite.`);return v;}
function same(a,b,name){if(JSON.stringify(a)!==JSON.stringify(b))throw new TypeError(`Unsupported ${name}.`);}
function near(a,b,name){if(!Number.isFinite(a)||!Number.isFinite(b)||Math.abs(a-b)>1e-10)throw new TypeError(`Inconsistent ${name}.`);}
function freezeDeep(o){if(o&&typeof o==='object'){Object.values(o).forEach(freezeDeep);Object.freeze(o);}return o;}
function requireTrainer(t){if(!known.has(t))throw new TypeError('Load data with createTrainer3D first.');}
export function createTrainer3D(input){
  if(input?.schemaVersion!==1||input.id!=='trainer-3d-v1')throw new TypeError('Unsupported trainer dataset.');
  same(input.fields,fields,'coefficient fields');same(input.terms,terms,'polynomial terms');
  for(const [key,range] of Object.entries(limits))same(input.limits?.[key],range,`${key} limits`);
  for(const key of perturbations)near(input.scales?.[key],limits[key][1],`${key} scale`);
  for(const key of axesNames){
    const axis=input.axes?.[key];
    if(!Array.isArray(axis)||axis.length<2||!Array.from(axis).every((v,i)=>Number.isFinite(v)&&(i===0||v>axis[i-1])))throw new TypeError(`Invalid ${key} axis.`);
    near(axis[0],limits[key][0],`${key} lower bound`);near(axis.at(-1),limits[key][1],`${key} upper bound`);
  }
  const shape=[...axesNames.map(k=>input.axes[k].length),terms.length,fields.length];
  function checkGrid(node,depth=0){
    if(depth===shape.length){if(!Number.isFinite(node))throw new TypeError('Nonfinite coefficient.');return;}
    if(!Array.isArray(node)||node.length!==shape[depth])throw new TypeError('Coefficient grid shape mismatch.');
    for(let i=0;i<node.length;i++)checkGrid(node[i],depth+1);
  }
  checkGrid(input.coefficients);
  const model=input.model,mp=model?.massProperties;
  if(model?.id!==input.id)throw new TypeError('Model identity mismatch.');
  for(const key of ['wingAreaM2','spanM','chordM'])positive(model[key],key);
  finiteVector(mp?.cgBodyM,'Centre of mass');finiteVector(model.momentReferenceBodyM,'Moment reference');
  mp.cgBodyM.forEach((v,i)=>near(v,model.momentReferenceBodyM[i],'Moment reference'));
  const combined=combineMassProperties(mp.components);
  near(mp.massKg,2.2,'Empty trainer mass');near(combined.massKg,mp.massKg,'Component total mass');
  combined.cgBodyM.forEach((v,i)=>near(v,mp.cgBodyM[i],'Component centre'));
  const body=createRigidBody(mp);
  combined.inertiaBodyKgM2.forEach((row,i)=>row.forEach((v,j)=>near(v,body.inertiaBodyKgM2[i][j],'Component inertia')));
  // Check dimensions also reproduce each supplied component tensor.
  for(const part of mp.components){
    const d=finiteVector(part.dimensionsM,'Component dimensions');d.forEach(v=>positive(v,'Component dimension'));
    if(part.distribution!=='uniform equivalent cuboid'||part.evidence!=='assumed')throw new TypeError('Unknown component mass distribution.');
    for(let i=0;i<3;i++)for(let j=0;j<3;j++){
      const expected=i===j?part.massKg*d.reduce((sum,v,k)=>sum+(k===i?0:v*v),0)/12:0;
      near(part.inertiaBodyKgM2[i][j],expected,'Component dimensions/inertia');
    }
  }
  if(input.provenance?.aerosandboxVersion!=='4.2.10'||!input.provenance?.sourceSha256)throw new TypeError('Missing pinned provenance.');
  const data=freezeDeep(structuredClone(input));
  const result=Object.freeze({data,body});known.add(result);return result;
}
function bounded(value,key){
  const [lo,hi]=limits[key];
  if(!Number.isFinite(value)||value<lo||value>hi)throw new RangeError(`${key} ${value} outside supported [${lo}, ${hi}].`);
  return value;
}
function bracket(axis,value,log=false){
  let i=0;while(i<axis.length-2&&value>axis[i+1])i++;
  const f=log?Math.log:x=>x;
  return [i,(f(value)-f(axis[i]))/(f(axis[i+1])-f(axis[i]))];
}
export function lookupTrainerCoefficients(trainer,input){
  requireTrainer(trainer);const data=trainer.data;
  for(const key of [...axesNames,...perturbations])bounded(input?.[key],key);
  const indices=axesNames.map(k=>bracket(data.axes[k],input[k],k==='reynolds'));
  const monomials=terms.map(term=>term.reduce((s,k)=>s*input[k]/data.scales[k],1));
  const out=Array(6).fill(0);
  for(let r=0;r<2;r++)for(let a=0;a<2;a++)for(let e=0;e<2;e++){
    const side=[r,a,e],weight=side.reduce((w,b,i)=>w*(b?indices[i][1]:1-indices[i][1]),1);
    const node=data.coefficients[indices[0][0]+r][indices[1][0]+a][indices[2][0]+e];
    for(let term=0;term<terms.length;term++)for(let k=0;k<6;k++)out[k]+=weight*monomials[term]*node[term][k];
  }
  if(!out.every(Number.isFinite))throw new RangeError('Nonfinite aerodynamic result.');
  return out;
}
export function trainerAerodynamicLoads(trainer,state,environment,controls){
  requireTrainer(trainer);
  const rho=positive(environment?.densityKgM3,'Air density'),mu=positive(environment?.dynamicViscosityPaS,'Dynamic viscosity');
  const wind=finiteVector(environment.windWorldMs,'Wind'),v=airRelativeVelocityBody(state,wind),speed=Math.hypot(...v);
  bounded(speed,'airspeedMs');if(v[0]<=0)throw new RangeError('Reverse airflow is unsupported.');
  const m=trainer.data.model,rad=180/Math.PI;
  const conditions={reynolds:rho*speed*m.chordM/mu,alphaDeg:Math.atan2(v[2],v[0])*rad,betaDeg:Math.atan2(v[1],Math.hypot(v[0],v[2]))*rad,
    elevatorDeg:controls?.elevatorDeg,aileronDeg:controls?.aileronDeg,rudderDeg:controls?.rudderDeg,
    pHat:state.angularVelocityBodyRadS[0]*m.spanM/(2*speed),qHat:state.angularVelocityBodyRadS[1]*m.chordM/(2*speed),rHat:state.angularVelocityBodyRadS[2]*m.spanM/(2*speed)};
  const coefficients=lookupTrainerCoefficients(trainer,conditions),qS=.5*rho*speed*speed*m.wingAreaM2;
  const forceBodyN=coefficients.slice(0,3).map(c=>c*qS);
  const momentBodyNm=coefficients.slice(3).map((c,i)=>c*qS*(i===1?m.chordM:m.spanM));
  const dragN=-forceBodyN.reduce((sum,f,i)=>sum+f*v[i]/speed,0);
  if(!(dragN>=0)||![...forceBodyN,...momentBodyNm].every(Number.isFinite))throw new RangeError('Nonphysical aerodynamic load.');
  return {forceBodyN,momentBodyNm,coefficients,conditions,airspeedMs:speed,dragN};
}
export function trainerFlightLoads(trainer,state,environment,controls,gravityWorldMs2,external){
  const aero=trainerAerodynamicLoads(trainer,state,environment,controls);
  const gravity=finiteVector(gravityWorldMs2,'Gravity');
  const extra=external??{forceBodyN:[0,0,0],forceWorldN:[0,0,0],momentBodyNm:[0,0,0]};
  const fb=finiteVector(extra.forceBodyN,'External body force'),fw=finiteVector(extra.forceWorldN,'External world force'),mb=finiteVector(extra.momentBodyNm,'External moment');
  return {forceBodyN:aero.forceBodyN.map((v,i)=>v+fb[i]),momentBodyNm:aero.momentBodyNm.map((v,i)=>v+mb[i]),
    forceWorldN:gravity.map((v,i)=>v*trainer.body.massKg+fw[i])};
}
