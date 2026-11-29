// Compliant flat-runway contact. No tyre spin/static friction/steering/controller.
import {bodyToWorld,worldToBody,createState,stepRigidBody} from './rigid-body.js';
import {dot,add,scale,cross,vector,positive,finite,freeze} from './ground-math.js';
export const WHEEL_CONTACT_VERSION='trainer-wheel-contact-1';
const known=new WeakSet();
export function createWheelContacts(config){
  if(!Array.isArray(config?.wheels)||!config.wheels.length)throw new TypeError('Wheel definitions required.');
  const names=new Set();
  function point(p){
    if(typeof p.id!=='string'||!p.id||names.has(p.id))throw new TypeError('Unique contact/guard IDs required.');
    names.add(p.id);return {id:p.id,offsetBodyM:vector(p.offsetBodyM,'Contact station')};
  }
  const wheels=Array.from(config.wheels,p=>{
    const w={...point(p)};
    for(const k of ['springNPerM','damperNsPerM','maxCompressionM','slipRegularizationMs'])w[k]=positive(p[k],k);
    for(const k of ['rollingCoefficient','lateralCoefficient']){
      if(!Number.isFinite(p[k])||p[k]<0||p[k]>1)throw new RangeError(`${k} must be in [0,1].`);w[k]=p[k];
    }
    w.headingRad=finite(p.headingRad,'Wheel heading');return w;
  });
  if(config.guards!==undefined&&!Array.isArray(config.guards))throw new TypeError('Guard array required.');
  const guards=Array.from(config.guards??[],point),model=freeze({version:WHEEL_CONTACT_VERSION,wheels,guards,
    evidence:String(config.evidence??'Assumed contact parameters; not measured.')});
  known.add(model);return model;
}
export function createTrainerWheelContacts(){
  const base={headingRad:0,maxCompressionM:.035,slipRegularizationMs:.05,rollingCoefficient:.035,lateralCoefficient:.6};
  return createWheelContacts({wheels:[
    {...base,id:'main-left',offsetBodyM:[-.08,-.22,.18],springNPerM:2500,damperNsPerM:35},
    {...base,id:'main-right',offsetBodyM:[-.08,.22,.18],springNPerM:2500,damperNsPerM:35},
    {...base,id:'nose',offsetBodyM:[.4,0,.18],springNPerM:1000,damperNsPerM:14}],
    guards:[{id:'left-wingtip',offsetBodyM:[.0915,-.9,-.09475]},
      {id:'right-wingtip',offsetBodyM:[.0915,.9,-.09475]},
      {id:'tail',offsetBodyM:[-1.0185,0,-.02475]},
      {id:'fuselage-belly',offsetBodyM:[-.1685,0,.08025]},
      {id:'propeller-bottom',offsetBodyM:[.4815,0,.15765]}],
    evidence:'Assumed tricycle contact stations, compliance and dry-runway friction. Fixed empty trainer; guards are discrete points, not complete collision geometry.'});
}
function requireModel(model){if(!known.has(model))throw new TypeError('Use createWheelContacts.');}
export function wheelContactLoads(model,input,runwayDownM=0){
  requireModel(model);finite(runwayDownM,'Runway datum');
  const state=createState(input),q=state.orientationBodyToWorld;
  function station(p){
    const r=bodyToWorld(q,p.offsetBodyM),position=add(state.positionWorldM,r);
    const velocity=add(state.velocityWorldMs,bodyToWorld(q,cross(state.angularVelocityBodyRadS,p.offsetBodyM)));
    return {r,position,velocity};
  }
  for(const guard of model.guards){if(station(guard).position[2]>runwayDownM)throw new RangeError(`Structural ground strike: ${guard.id}.`);}
  let forceWorld=[0,0,0],momentWorld=[0,0,0],springEnergyJ=0,dissipationW=0;
  const contacts=model.wheels.map(w=>{
    const p=station(w),compression=Math.max(0,p.position[2]-runwayDownM),rate=p.velocity[2];
    if(compression>w.maxCompressionM)throw new RangeError(`Wheel over-compression: ${w.id}.`);
    const normal=compression>0?Math.max(0,w.springNPerM*compression+w.damperNsPerM*rate):0;
    let f=[0,0,-normal],frictionPowerW=0,rollingVelocityMs=0,lateralVelocityMs=0;
    if(normal>0){
      const direction=bodyToWorld(q,[Math.cos(w.headingRad),Math.sin(w.headingRad),0]),length=Math.hypot(direction[0],direction[1]);
      if(length<.1)throw new RangeError('Wheel heading nearly perpendicular to runway.');
      const forward=[direction[0]/length,direction[1]/length,0],side=[-forward[1],forward[0],0];
      rollingVelocityMs=dot(p.velocity,forward);lateralVelocityMs=dot(p.velocity,side);
      let u=Math.tanh(rollingVelocityMs/w.slipRegularizationMs),v=Math.tanh(lateralVelocityMs/w.slipRegularizationMs);
      // Combined normalized force demand must lie inside the friction ellipse.
      const demand=Math.max(1,Math.hypot(w.rollingCoefficient?u:0,w.lateralCoefficient?v:0));u/=demand;v/=demand;
      const friction=add(scale(forward,-normal*w.rollingCoefficient*u),scale(side,-normal*w.lateralCoefficient*v));
      f=add(f,friction);frictionPowerW=dot(friction,p.velocity);
    }
    const elastic=.5*w.springNPerM*compression*compression;
    // Contact work plus change in stored spring energy is nonpositive.
    const dissipation=frictionPowerW+(w.springNPerM*compression-normal)*rate;
    springEnergyJ+=elastic;dissipationW+=dissipation;
    forceWorld=add(forceWorld,f);momentWorld=add(momentWorld,cross(p.r,f));
    return {id:w.id,compressionM:compression,normalN:normal,loaded:normal>0,geometricContact:compression>0,
      gapM:runwayDownM-p.position[2],pointVelocityWorldMs:p.velocity,forceWorldN:f,
      rollingVelocityMs,lateralVelocityMs,frictionPowerW,dissipationW:dissipation};
  });
  const momentBodyNm=worldToBody(q,momentWorld);
  if(![...forceWorld,...momentBodyNm,springEnergyJ,dissipationW].every(Number.isFinite))throw new RangeError('Nonfinite wheel load.');
  return {forceBodyN:[0,0,0],forceWorldN:forceWorld,momentBodyNm,contacts,springEnergyJ,dissipationW};
}
// Integrate pure loads including wheel contact. No state is returned on failure.
// Contact events are endpoint brackets, not exact roots of a rigid impact law.
export function stepWithWheelContacts(body,model,state,dtS,otherLoads,options={}){
  requireModel(model);positive(dtS,'Output step');if(dtS>.02)throw new RangeError('Contact output step must be <= 0.02 s.');
  if(typeof otherLoads!=='function')throw new TypeError('Explicit other-load callback required.');
  const requested=options.maxSubstepS??.0005;
  if(!Number.isFinite(requested)||requested<=0||requested>.0005)throw new RangeError('Contact substep must be in (0, 0.0005] s.');
  const datum=options.runwayDownM??0;finite(datum,'Runway datum');
  // Conservative stiffness/damping bound also accounts for contact moment arms.
  const inverseBound=Math.max(...body.inverseInertia.map(row=>row.reduce((s,v)=>s+Math.abs(v),0)));
  const stiffness=model.wheels.reduce((sum,w)=>sum+w.springNPerM*(1/body.massKg+dot(w.offsetBodyM,w.offsetBodyM)*inverseBound),0);
  const damping=model.wheels.reduce((sum,w)=>sum+(w.damperNsPerM+w.lateralCoefficient*body.massKg*9.80665/w.slipRegularizationMs)*(1/body.massKg+dot(w.offsetBodyM,w.offsetBodyM)*inverseBound),0);
  const maxStep=Math.min(requested,.5/(Math.sqrt(stiffness)+damping)),n=Math.ceil(dtS/maxStep);
  if(n>10000)throw new RangeError('Contact step exceeds supported stiffness/substep budget.');
  const h=dtS/n,events=[];let s=state,previous=wheelContactLoads(model,s,datum);
  for(let i=0;i<n;i++){
    const before=s.timeS;
    s=stepRigidBody(body,s,h,stage=>{
      const wheel=wheelContactLoads(model,stage,datum),extra=otherLoads(stage);
      return {forceBodyN:vector(extra.forceBodyN,'Other body force'),
        forceWorldN:add(wheel.forceWorldN,vector(extra.forceWorldN,'Other world force')),
        momentBodyNm:add(wheel.momentBodyNm,vector(extra.momentBodyNm,'Other body moment'))};
    });
    const current=wheelContactLoads(model,s,datum);
    current.contacts.forEach((c,j)=>{if(c.geometricContact!==previous.contacts[j].geometricContact)events.push({wheel:c.id,type:c.geometricContact?'contact':'separation',timeBracketS:[before,s.timeS]});});
    previous=current;
  }
  return {state:s,contact:previous,events,substeps:n,substepS:h};
}
