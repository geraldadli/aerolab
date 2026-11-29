// Geometric assessment only: never changes the computed trajectory.
// World axes forward/right/down, runway datum z=0, dimensions in metres.
import {bodyToWorld,createState} from './rigid-body.js';
import {freeze} from './ground-math.js';
export const SITE_VERSION='trainer-finite-site-1';
const axes=[[1,0,0],[0,1,0],[0,0,1]],EPS=1e-9;
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const length=a=>Math.hypot(...a),unit=a=>a.map(v=>v/length(a));
const known=new WeakSet();
export function createFlightSite(input={}){
  for(const k of Object.keys(input))if(!['runway','obstacles','contactMarginM','endClearanceM','timeToleranceS'].includes(k))throw new TypeError(`Unknown site setting: ${k}.`);
  const runway=input.runway??{startM:-2,endM:160,halfWidthM:3};
  if(Object.keys(runway).some(k=>!['startM','endM','halfWidthM'].includes(k))||![runway.startM,runway.endM,runway.halfWidthM].every(Number.isFinite)||runway.startM>=runway.endM||runway.halfWidthM<=0)throw new RangeError('Invalid runway rectangle.');
  const contactMarginM=input.contactMarginM??.01,endClearanceM=input.endClearanceM??.05,timeToleranceS=input.timeToleranceS??.0001;
  if(!Number.isFinite(contactMarginM)||contactMarginM<0||contactMarginM>1||!Number.isFinite(endClearanceM)||endClearanceM<0||endClearanceM>2||!Number.isFinite(timeToleranceS)||timeToleranceS<1e-6||timeToleranceS>.001)throw new RangeError('Invalid site tolerance.');
  const raw=input.obstacles??[{id:'departure-obstacle',minWorldM:[165,-4,-15],maxWorldM:[167,4,0]}];
  if(!Array.isArray(raw)||raw.length>32)throw new TypeError('At most 32 finite obstacles supported.');
  const ids=new Set(),obstacles=raw.map(o=>{
    if(!o||Object.keys(o).some(k=>!['id','minWorldM','maxWorldM'].includes(k))||typeof o.id!=='string'||!o.id||ids.has(o.id))throw new TypeError('Unique obstacle ID required.');
    ids.add(o.id);
    for(const k of ['minWorldM','maxWorldM'])if(!Array.isArray(o[k])||o[k].length!==3||!o[k].every(Number.isFinite))throw new TypeError('Finite obstacle coordinates required.');
    if(o.minWorldM.some((v,i)=>v>=o.maxWorldM[i])||o.maxWorldM[2]>0)throw new RangeError('Obstacle must have positive volume above the runway datum.');
    return {id:o.id,minWorldM:[...o.minWorldM],maxWorldM:[...o.maxWorldM]};
  });
  const site=freeze({version:SITE_VERSION,runway:{...runway},obstacles,contactMarginM,endClearanceM,timeToleranceS,
    rule:'Full-envelope lateral corridor for the entire assessed trace; full-envelope ground clearance before any part crosses the runway end. Obstacle contact or unresolved sweep cannot pass.'});
  known.add(site);return site;
}
export function prepareCollisionGeometry(envelope){
  if(envelope?.version!=='trainer-clearance-envelope-1'||!Array.isArray(envelope.parts)||!envelope.parts.length)throw new TypeError('Versioned full trainer envelope required.');
  const parts=envelope.parts.map(p=>{
    if(!Array.isArray(p.centerBodyM)||p.centerBodyM.length!==3||!p.centerBodyM.every(Number.isFinite))throw new TypeError('Finite component centre required.');
    if(p.kind==='sphere'){
      if(!Number.isFinite(p.radiusM)||p.radiusM<=0)throw new RangeError('Positive sphere radius required.');
      return {...p,radiusFromCG:length(p.centerBodyM)+p.radiusM};
    }
    let vertices,normals,edges;
    if(p.kind==='box'){
      if(!Array.isArray(p.halfSizeM)||p.halfSizeM.length!==3||!p.halfSizeM.every(v=>Number.isFinite(v)&&v>0))throw new RangeError('Positive box dimensions required.');
      vertices=[-1,1].flatMap(x=>[-1,1].flatMap(y=>[-1,1].map(z=>add(p.centerBodyM,[x,y,z].map((v,i)=>v*p.halfSizeM[i])))));
      normals=edges=axes;
    }else if(p.kind==='disk'){
      if(![p.radiusM,p.halfThicknessM].every(v=>Number.isFinite(v)&&v>0))throw new RangeError('Positive propeller bounds required.');
      // Circumscribed 32-sided prism includes the complete finite-thickness disk.
      // Maximum radial excess is r*(sec(pi/32)-1), 0.738 mm for this trainer.
      const n=32,r=p.radiusM/Math.cos(Math.PI/n),ring=Array.from({length:n},(_,i)=>[0,r*Math.cos(2*Math.PI*i/n),r*Math.sin(2*Math.PI*i/n)]);
      vertices=[-p.halfThicknessM,p.halfThicknessM].flatMap(x=>ring.map(v=>add(p.centerBodyM,[x,v[1],v[2]])));
      normals=[axes[0],...ring.map((_,i)=>[0,Math.cos(2*Math.PI*(i+.5)/n),Math.sin(2*Math.PI*(i+.5)/n)])];
      edges=[axes[0],...ring.map((v,i)=>sub(ring[(i+1)%n],v))];
    }else throw new TypeError('Unsupported collision component.');
    return {...p,vertices,normals,edges,radiusFromCG:Math.max(...vertices.map(length))};
  });
  return freeze({version:SITE_VERSION,parts,propellerPrismSides:32});
}
function pose(part,state){
  const world=v=>add(state.positionWorldM,bodyToWorld(state.orientationBodyToWorld,v));
  if(part.kind==='sphere'){
    const center=world(part.centerBodyM);return {part,center,min:center.map(v=>v-part.radiusM),max:center.map(v=>v+part.radiusM)};
  }
  const vertices=part.vertices.map(world);
  return {part,vertices,min:axes.map((_,i)=>Math.min(...vertices.map(v=>v[i]))),max:axes.map((_,i)=>Math.max(...vertices.map(v=>v[i]))),
    normals:part.normals.map(v=>bodyToWorld(state.orientationBodyToWorld,v)),edges:part.edges.map(v=>bodyToWorld(state.orientationBodyToWorld,v))};
}
const overlap=(a,b)=>a.min.every((v,i)=>v<=b.max[i]+EPS&&a.max[i]>=b.min[i]-EPS);
function obstacleBounds(o,margin){return {min:o.minWorldM.map(v=>v-margin),max:o.maxWorldM.map(v=>v+margin)};}
function intersects(p,box){
  if(!overlap(p,box))return false;
  if(p.part.kind==='sphere')return Math.hypot(...p.center.map((v,i)=>Math.max(box.min[i]-v,0,v-box.max[i])))<=p.part.radiusM+EPS;
  // Complete separating-axis set for a convex prism against a world-axis box.
  const center=box.min.map((v,i)=>(v+box.max[i])/2),half=box.min.map((v,i)=>(box.max[i]-v)/2);
  for(const raw of [...axes,...p.normals,...p.edges.flatMap(e=>axes.map(a=>cross(e,a)))]){
    if(length(raw)<1e-12)continue;
    const axis=unit(raw),values=p.vertices.map(v=>dot(axis,v)),c=dot(axis,center),r=axis.reduce((s,v,i)=>s+Math.abs(v)*half[i],0);
    if(Math.max(...values)<c-r-EPS||Math.min(...values)>c+r+EPS)return false;
  }
  return true;
}
function summarize(parts){return {min:axes.map((_,i)=>Math.min(...parts.map(p=>p.min[i]))),max:axes.map((_,i)=>Math.max(...parts.map(p=>p.max[i])))};}
function boundaryFailure(site,bounds){
  const r=site.runway;
  if(bounds.min[0]<r.startM-EPS)return 'runway-start';
  if(bounds.min[1]<-r.halfWidthM-EPS||bounds.max[1]>r.halfWidthM+EPS)return 'departure-side';
  if(bounds.max[0]>=r.endM-EPS&&-bounds.max[2]<site.endClearanceM-EPS)return 'runway-end-low';
  return null;
}
function angleBetween(a,b){
  const qa=a.orientationBodyToWorld,qb=b.orientationBodyToWorld;
  if(qa.every((v,i)=>v===qb[i])||qa.every((v,i)=>v===-qb[i]))return 0;
  return 2*Math.acos(Math.min(1,Math.abs(dot(qa,qb))));
}
function segmentBoxDistance(a,b,box){
  const v=sub(b,a),cuts=[0,1];
  for(let i=0;i<3;i++)if(v[i]!==0)for(const bound of [box.min[i],box.max[i]]){const t=(bound-a[i])/v[i];if(t>0&&t<1)cuts.push(t);}
  cuts.sort((x,y)=>x-y);
  const distance=t=>Math.hypot(...a.map((x,i)=>Math.max(box.min[i]-x-t*v[i],0,x+t*v[i]-box.max[i])));
  let best=Math.min(distance(0),distance(1));
  for(let j=1;j<cuts.length;j++){
    const lo=cuts[j-1],hi=cuts[j],mid=(lo+hi)/2;let numerator=0,denominator=0;
    for(let i=0;i<3;i++){
      const x=a[i]+mid*v[i],bound=x<box.min[i]?box.min[i]:x>box.max[i]?box.max[i]:null;
      if(bound!==null){numerator+=v[i]*(a[i]-bound);denominator+=v[i]*v[i];}
    }
    const t=denominator?Math.max(lo,Math.min(hi,-numerator/denominator)):mid;
    best=Math.min(best,distance(lo),distance(hi),distance(t));
  }
  return best;
}
export function interpolateSiteState(a,b,f){
  if(!Number.isFinite(f)||f<0||f>1)throw new RangeError('Interpolation fraction must be in [0,1].');
  const qa=a.orientationBodyToWorld,qb=[...b.orientationBodyToWorld];let d=dot(qa,qb);if(d<0){d=-d;for(let i=0;i<4;i++)qb[i]*=-1;}
  const theta=Math.acos(Math.min(1,d)),w=theta<1e-8?[1-f,f]:[Math.sin((1-f)*theta)/Math.sin(theta),Math.sin(f*theta)/Math.sin(theta)];
  const mix=(x,y)=>x.map((v,i)=>v+(y[i]-v)*f);
  return createState({timeS:a.timeS+(b.timeS-a.timeS)*f,positionWorldM:mix(a.positionWorldM,b.positionWorldM),velocityWorldMs:mix(a.velocityWorldMs,b.velocityWorldMs),
    orientationBodyToWorld:qa.map((v,i)=>w[0]*v+w[1]*qb[i]),angularVelocityBodyRadS:mix(a.angularVelocityBodyRadS,b.angularVelocityBodyRadS)});
}
export function checkSitePose(geometry,site,input){
  if(!known.has(site))throw new TypeError('Use createFlightSite.');
  const state=createState(input),parts=geometry.parts.map(p=>pose(p,state)),bounds=summarize(parts);
  const collisions=site.obstacles.flatMap(o=>parts.filter(p=>intersects(p,obstacleBounds(o,site.contactMarginM))).map(p=>({obstacleId:o.id,part:p.part.id})));
  const boundary=boundaryFailure(site,bounds);
  const boundaryPart=boundary==='runway-end-low'?parts.reduce((a,b)=>a.max[2]>b.max[2]?a:b).part.id:boundary?parts.find(p=>boundaryFailure(site,p)===boundary)?.part.id:null;
  return {timeS:state.timeS,bounds,collisions,boundary,boundaryPart,
    lateralMarginM:Math.min(bounds.min[1]+site.runway.halfWidthM,site.runway.halfWidthM-bounds.max[1]),
    minimumHeightM:-bounds.max[2],beyondRunwayEnd:bounds.min[0]>site.runway.endM,
    ok:!boundary&&!collisions.length};
}
function sweep(geometry,site,a,b,depth=0){
  const pa=geometry.parts.map(p=>pose(p,a)),pb=geometry.parts.map(p=>pose(p,b)),theta=angleBetween(a,b);
  // Bound deviation from the chord joining each vertex's endpoint positions.
  // Triangle inequality and concavity of sin give <= 2 R sin(theta/4)
  // for shortest arcs theta<=pi. Translation is linear and adds no deviation.
  // The padded endpoint AABB therefore contains the entire interpolated sweep.
  const swept=pa.map((p,i)=>{const pad=2*p.part.radiusFromCG*Math.sin(theta/4);return {min:p.min.map((v,k)=>Math.min(v,pb[i].min[k])-pad),max:p.max.map((v,k)=>Math.max(v,pb[i].max[k])+pad)};});
  const bounds=summarize(swept),boundary=boundaryFailure(site,bounds);
  const candidates=site.obstacles.flatMap(o=>swept.flatMap((p,i)=>overlap(p,obstacleBounds(o,site.contactMarginM))?[{obstacleId:o.id,part:geometry.parts[i].id}]:[]));
  if(!boundary&&!candidates.length)return null;
  if(b.timeS-a.timeS<=site.timeToleranceS||depth>=24){
    const middle=interpolateSiteState(a,b,.5),samples=[checkSitePose(geometry,site,a),checkSitePose(geometry,site,middle),checkSitePose(geometry,site,b)];
    const hit=samples.find(s=>!s.ok);
    return {type:hit?'envelope-contact':'unresolved-sweep',timeBracketS:[a.timeS,b.timeS],boundary:hit?.boundary??boundary,
      part:hit?.collisions[0]?.part??hit?.boundaryPart??candidates[0]?.part??null,obstacleId:hit?.collisions[0]?.obstacleId??candidates[0]?.obstacleId??null,
      message:hit?'Aircraft envelope touches the site limit or obstacle margin.':'Swept bounds overlap; clearance is not established at the configured time tolerance.'};
  }
  // Static SAT may eliminate a coarse swept-AABB corner overlap. When there is
  // no rotation, convex translation is enclosed by each component's endpoint
  // hull; a separating axis common to all endpoint vertices proves separation.
  if(theta<1e-10&&!boundary){
    const allSeparated=site.obstacles.every(o=>pa.every((p,i)=>{
      const box=obstacleBounds(o,site.contactMarginM);
      if(!overlap(swept[i],box))return true;
      if(p.part.kind==='sphere')return segmentBoxDistance(p.center,pb[i].center,box)>p.part.radiusM+EPS;
      return !intersects({...p,vertices:[...p.vertices,...pb[i].vertices],min:swept[i].min,max:swept[i].max},box);
    }));
    if(allSeparated)return null;
  }
  const mid=interpolateSiteState(a,b,.5);
  return sweep(geometry,site,a,mid,depth+1)??sweep(geometry,site,mid,b,depth+1);
}
export function assessFlightSite(envelope,site,trace,{sourceRunOk=false}={}){
  if(!known.has(site))throw new TypeError('Use createFlightSite.');
  if(!Array.isArray(trace)||trace.length<2)throw new TypeError('At least two ordered physical states required.');
  if(typeof sourceRunOk!=='boolean')throw new TypeError('Explicit boolean source-run status required.');
  const states=trace.map(row=>createState(row.state??row));
  for(let i=1;i<states.length;i++)if(states[i].timeS<=states[i-1].timeS||states[i].timeS-states[i-1].timeS>.1+EPS)throw new RangeError('Strictly increasing samples, at most 0.1 s apart, required.');
  const geometry=prepareCollisionGeometry(envelope),samples=[],passages=site.obstacles.map(o=>({obstacleId:o.id,passed:false,timeBracketS:null}));
  const first=checkSitePose(geometry,site,states[0]);samples.push(first);
  let failure=first.ok?null:{type:'envelope-contact',timeBracketS:[states[0].timeS,states[0].timeS],boundary:first.boundary,part:first.collisions[0]?.part??first.boundaryPart,obstacleId:first.collisions[0]?.obstacleId??null,message:'Initial aircraft envelope touches a site limit or obstacle margin.'};
  let endPassage=null,lastCertifiedIndex=first.ok?0:-1;
  for(let i=1;i<states.length&&!failure;i++){
    failure=sweep(geometry,site,states[i-1],states[i]);
    if(failure)break;
    const now=checkSitePose(geometry,site,states[i]);samples.push(now);lastCertifiedIndex=i;
    if(!endPassage&&first.bounds.max[0]<site.runway.endM&&now.beyondRunwayEnd)endPassage={timeBracketS:[states[i-1].timeS,states[i].timeS]};
    passages.forEach((p,j)=>{
      const o=site.obstacles[j];
      if(!p.passed&&first.bounds.max[0]<o.minWorldM[0]-site.contactMarginM&&now.bounds.min[0]>o.maxWorldM[0]+site.contactMarginM){p.passed=true;p.timeBracketS=[states[i-1].timeS,states[i].timeS];}
    });
  }
  const complete=sourceRunOk&&!failure&&passages.every(p=>p.passed)&&!!endPassage;
  return {version:SITE_VERSION,status:failure?'blocked':complete?'passed':'incomplete',ok:complete,sourceRunOk,site,passages,endPassage,failure,samples,lastCertifiedIndex,
    minimumLateralMarginM:Math.min(...samples.map(s=>s.lateralMarginM)),
    scope:'Geometric acceptance of the supplied trace under linear translation / shortest-arc quaternion interpolation. Conservative aircraft bounds and 32-sided outer propeller prism; no collision response or measured flight validation.'};
}
