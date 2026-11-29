// Assumed engineering approximation, NOT AeroSandbox low-Re validation.
// Contract: docs/flight-ground-contract.md. Production and stage 1C are unchanged.
import {airRelativeVelocityBody,geometryVectorToBody} from './rigid-body.js';
import {trainerAerodynamicLoads,lookupTrainerCoefficients} from './trainer-3d.js';
import {dot,add,scale,cross,positive,freeze} from './ground-math.js';
export const LOW_SPEED_VERSION='trainer-low-speed-1';
const rad=Math.PI/180,known=new WeakSet();
export function createLowSpeedAir(trainer){
  lookupTrainerCoefficients(trainer,{reynolds:350000,alphaDeg:0,elevatorDeg:0,betaDeg:0,aileronDeg:0,rudderDeg:0,pHat:0,qHat:0,rHat:0});
  // Validate trainer identity through its existing public adapter without accepting
  // arbitrary mass/CG revisions under this geometry's version.
  const m=trainer?.data?.model;
  if(trainer?.data?.id!=='trainer-3d-v1'||m?.massProperties?.massKg!==2.2)throw new TypeError('Requires trainer-3d-v1.');
  const cg=m.massProperties.cgBodyM;
  if(cg.some((v,i)=>Math.abs(v-[-.1315,0,-.00525][i])>1e-10))throw new TypeError('Unsupported centre of mass.');
  const offset=xyz=>geometryVectorToBody(xyz).map((v,i)=>v-cg[i]);
  const panels=[];
  function panel(id,xyz,area,aspectRatio,incidence,dihedral,camber,control,gain,vertical=false){
    const i=incidence*rad,d=dihedral*rad;
    const chord=[Math.cos(i),0,-Math.sin(i)];
    const span=vertical?[0,0,-1]:[Math.sin(i)*Math.sin(d),Math.cos(d),Math.cos(i)*Math.sin(d)];
    panels.push({id,offsetBodyM:offset(xyz),areaM2:area,aspectRatio,chord,span,normal:cross(chord,span),
      liftSlopePerRad:2*Math.PI/(1+2/aspectRatio),clLimit:1.2,cd0:.025,broadsideCd:1.8,
      spanwiseCd:.08,efficiency:.8,camberDeg:camber,control,controlGain:gain});
  }
  for(const side of [-1,1]){
    const d=-side*Math.atan(.05/.9)/rad;
    panel(`wing-inner-${side}`,[.09,side*.225,.0625],.144,6,2,d,2,null,0);
    panel(`wing-outer-${side}`,[.1,side*.675,.0875],.126,6,2,d,2,'aileronDeg',-.55*side);
    panel(`tail-${side}`,[.985,side*.175,.0375],.056,4.375,0,0,0,'elevatorDeg',.6);
  }
  panel('fin',[1.0425,0,.165],.0459,1.588,0,0,0,'rudderDeg',.6,true);
  // Distributed equivalent fuselage drag area. No additional mass is introduced.
  const bodies=[-.25,.3,.9].map((x,i)=>({id:`body-${i}`,offsetBodyM:offset([x,0,-.02]),dragAreaM2:[.004,.025,.025]}));
  const result=freeze({version:LOW_SPEED_VERSION,trainer,panels,bodies,blendMs:[8,10],maxLocalSpeedMs:15,
    evidence:'Assumed finite-wing/all-angle lift and distributed drag; not measured or low-Re AeroSandbox data.'});
  known.add(result);return result;
}
function controlsChecked(controls){
  for(const [key,lo,hi] of [['elevatorDeg',-12,5],['aileronDeg',-4,4],['rudderDeg',-4,4]]){
    const v=controls?.[key];if(!Number.isFinite(v)||v<lo||v>hi)throw new RangeError(`${key} outside stage 1C surface limits.`);
  }
}
export function lowSpeedAirLoads(model,state,environment,controls){
  if(!known.has(model))throw new TypeError('Use createLowSpeedAir.');
  controlsChecked(controls);
  const rho=positive(environment?.densityKgM3,'Density');positive(environment?.dynamicViscosityPaS,'Viscosity');
  const v=airRelativeVelocityBody(state,environment.windWorldMs),speed=Math.hypot(...v);
  if(speed>=10)return {...trainerAerodynamicLoads(model.trainer,state,environment,controls),regime:'aerosandbox',blend:1};
  // No division by CG speed: rotating in still air still creates local airflow.
  let force=[0,0,0],moment=[0,0,0],power=0;
  const samples=[];
  function accumulate(part,f,local){
    force=add(force,f);moment=add(moment,cross(part.offsetBodyM,f));power+=dot(f,local);
    samples.push({id:part.id,localVelocityBodyMs:local,forceBodyN:f});
  }
  function local(part){
    const flow=add(v,cross(state.angularVelocityBodyRadS,part.offsetBodyM));
    if(Math.hypot(...flow)>model.maxLocalSpeedMs)throw new RangeError('Low-speed local airflow exceeds 15 m/s.');
    return flow;
  }
  for(const p of model.panels){
    const flow=local(p),u=dot(flow,p.chord),w=dot(flow,p.normal),vs=dot(flow,p.span),crossSpeed=Math.hypot(u,w);
    const alpha=Math.atan2(w,u)+(p.camberDeg+(p.control?controls[p.control]*p.controlGain:0))*rad;
    const cl=p.clLimit*Math.tanh(p.liftSlopePerRad*Math.sin(2*alpha)/(2*p.clLimit));
    const cd=p.cd0+cl*cl/(Math.PI*p.efficiency*p.aspectRatio)+p.broadsideCd*Math.sin(alpha)**2;
    const qA=.5*rho*crossSpeed*crossSpeed*p.areaM2;
    let f=[0,0,0];
    if(crossSpeed>0){
      const flowAxis=scale(add(scale(p.chord,u),scale(p.normal,w)),1/crossSpeed);
      const liftAxis=scale(add(scale(p.chord,w),scale(p.normal,-u)),1/crossSpeed);
      f=add(scale(liftAxis,qA*cl),scale(flowAxis,-qA*cd));
    }
    f=add(f,scale(p.span,-.5*rho*p.areaM2*p.spanwiseCd*vs*Math.abs(vs)));
    accumulate(p,f,flow);
  }
  for(const p of model.bodies){const flow=local(p);accumulate(p,flow.map((x,i)=>-.5*rho*p.dragAreaM2[i]*x*Math.abs(x)),flow);}
  let blend=0;
  if(speed>8){
    // This call must throw on unsupported conditions, never silently fall back.
    const high=trainerAerodynamicLoads(model.trainer,state,environment,controls),t=(speed-8)/2;
    blend=t*t*(3-2*t);force=add(scale(force,1-blend),scale(high.forceBodyN,blend));
    moment=add(scale(moment,1-blend),scale(high.momentBodyNm,blend));
  }
  if(![...force,...moment,power].every(Number.isFinite))throw new RangeError('Nonfinite low-speed load.');
  return {forceBodyN:force,momentBodyNm:moment,airspeedMs:speed,blend,regime:blend?'blend-assumed-low-speed':'assumed-low-speed',
    approximationPowerW:power,samples,evidence:model.evidence};
}
