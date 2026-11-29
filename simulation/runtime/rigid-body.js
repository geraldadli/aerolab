// Free rigid-body dynamics only. Contract: docs/flight-motion-contract.md.
// SI units; body/world x forward, y right, z down; quaternion maps body to world.
export const RIGID_BODY_VERSION = 'aerolab-rigid-body-1';
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const scale=(a,s)=>a.map(x=>x*s);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const mv=(a,v)=>a.map(row=>dot(row,v));
const freezeMatrix=a=>Object.freeze(a.map(row=>Object.freeze([...row])));
function finite(value,name){if(!Number.isFinite(value))throw new TypeError(`${name} must be finite.`);return value;}
function vector(a,n,name){
  if(!Array.isArray(a)||a.length!==n||!Array.from(a).every(Number.isFinite))throw new TypeError(`${name} must contain ${n} finite numbers.`);
  return [...a];
}
function symmetricMatrix(input){
  if(!Array.isArray(input)||input.length!==3)throw new TypeError('Inertia must be a 3 by 3 matrix.');
  const a=input.map(row=>vector(row,3,'Inertia row'));
  const size=Math.max(...a.flat().map(Math.abs));
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){
    if(Math.abs(a[i][j]-a[j][i])>size*1e-12)throw new RangeError('Inertia must be symmetric.');
    a[i][j]=a[j][i]=(a[i][j]+a[j][i])/2;
  }
  return a;
}
function principalMoments(a){
  // Jacobi diagonalization of a symmetric, scaled 3x3 matrix.
  const m=a.map(row=>[...row]);
  for(let iteration=0;iteration<32;iteration++){
    let p=0,q=1;
    for(const [i,j] of [[0,2],[1,2]])if(Math.abs(m[i][j])>Math.abs(m[p][q])){p=i;q=j;}
    if(Math.abs(m[p][q])<1e-15)break;
    const tau=(m[q][q]-m[p][p])/(2*m[p][q]);
    const t=(tau<0?-1:1)/(Math.abs(tau)+Math.hypot(1,tau)),c=1/Math.hypot(1,t),s=t*c;
    m[p][p]-=t*m[p][q];m[q][q]+=t*m[p][q];m[p][q]=m[q][p]=0;
    for(let k=0;k<3;k++)if(k!==p&&k!==q){
      const kp=m[k][p],kq=m[k][q];
      m[k][p]=m[p][k]=c*kp-s*kq;m[k][q]=m[q][k]=s*kp+c*kq;
    }
  }
  return [m[0][0],m[1][1],m[2][2]].sort((x,y)=>x-y);
}
function physicalInertia(input,allowSingular=false){
  const a=symmetricMatrix(input),size=Math.max(...a.flat().map(Math.abs));
  if(size===0){if(allowSingular)return a;throw new RangeError('Inertia must be positive definite.');}
  const e=principalMoments(a.map(row=>row.map(x=>x/size)));
  if(allowSingular?e[0]<-1e-12:e[0]<=1e-10*e[2])throw new RangeError('Inertia is nonpositive or ill-conditioned.');
  if(e[2]>e[0]+e[1]+1e-10*e[2])throw new RangeError('Inertia violates physical principal-moment inequalities.');
  return a;
}
function inverse(a){
  const size=Math.max(...a.flat().map(Math.abs));
  const [[x,b,c],[,y,d],[,,z]]=a.map(row=>row.map(v=>v/size));
  const A=y*z-d*d,B=c*d-b*z,C=b*d-c*y,D=x*z-c*c,E=b*c-x*d,F=x*y-b*b;
  const det=x*A+b*B+c*C;
  const result=[[A,B,C],[B,D,E],[C,E,F]].map(row=>row.map(v=>v/det/size));
  if(!result.flat().every(Number.isFinite))throw new RangeError('Inertia inverse is not finite.');
  return result;
}
const knownBodies=new WeakSet();
export function createRigidBody({massKg,inertiaBodyKgM2}){
  if(!(finite(massKg,'Mass')>0))throw new RangeError('Mass must be positive.');
  const inertia=physicalInertia(inertiaBodyKgM2);
  const body=Object.freeze({massKg,inertiaBodyKgM2:freezeMatrix(inertia),inverseInertia:freezeMatrix(inverse(inertia))});
  knownBodies.add(body);return body;
}
function requireBody(body){if(!knownBodies.has(body))throw new TypeError('Use createRigidBody to validate the model first.');}

export function normalizeQuaternion(input){
  const q=vector(input,4,'Quaternion'),length=Math.hypot(...q);
  if(!(length>1e-12)||!Number.isFinite(length))throw new RangeError('Quaternion norm must be finite and nonzero.');
  return q.map(x=>x/length);
}
function product([w,x,y,z],[a,b,c,d]){
  return [w*a-x*b-y*c-z*d,w*b+x*a+y*d-z*c,w*c-x*d+y*a+z*b,w*d+x*c-y*b+z*a];
}
export function quaternionMultiply(a,b){return product(vector(a,4,'Quaternion'),vector(b,4,'Quaternion'));}
function rotate(q,v){
  const t=scale(cross(q.slice(1),v),2);
  return add(v,add(scale(t,q[0]),cross(q.slice(1),t)));
}
export function bodyToWorld(q,v){return rotate(normalizeQuaternion(q),vector(v,3,'Body vector'));}
export function worldToBody(q,v){const u=normalizeQuaternion(q);return rotate([u[0],-u[1],-u[2],-u[3]],vector(v,3,'World vector'));}
export function quaternionFromEuler(roll,pitch,yaw){
  [roll,pitch,yaw].forEach(v=>finite(v,'Euler angle'));
  const cr=Math.cos(roll/2),sr=Math.sin(roll/2),cp=Math.cos(pitch/2),sp=Math.sin(pitch/2),cy=Math.cos(yaw/2),sy=Math.sin(yaw/2);
  return normalizeQuaternion([cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]);
}
export function eulerFromQuaternion(input){
  const [w,x,y,z]=normalizeQuaternion(input);
  return [Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),Math.asin(Math.max(-1,Math.min(1,2*(w*y-z*x)))),Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))];
}
export function slerpQuaternion(a,b,fraction){
  if(!Number.isFinite(fraction)||fraction<0||fraction>1)throw new RangeError('Interpolation fraction must be 0–1.');
  const p=normalizeQuaternion(a);let q=normalizeQuaternion(b),cos=dot(p,q);
  if(cos<0){q=scale(q,-1);cos=-cos;}
  if(cos>.9995)return normalizeQuaternion(add(scale(p,1-fraction),scale(q,fraction)));
  const angle=Math.acos(Math.max(-1,Math.min(1,cos))),s=Math.sin(angle);
  return normalizeQuaternion(add(scale(p,Math.sin((1-fraction)*angle)/s),scale(q,Math.sin(fraction*angle)/s)));
}
export function geometryVectorToBody(v){const [x,y,z]=vector(v,3,'Geometry vector');return [-x,y,-z];}
export function geometryInertiaToBody(input){
  const a=symmetricMatrix(input),sign=[-1,1,-1];
  return a.map((row,i)=>row.map((v,j)=>v*sign[i]*sign[j]));
}

export function createState(input){
  return Object.freeze({timeS:finite(input.timeS,'Time'),
    positionWorldM:Object.freeze(vector(input.positionWorldM,3,'Position')),
    velocityWorldMs:Object.freeze(vector(input.velocityWorldMs,3,'Velocity')),
    orientationBodyToWorld:Object.freeze(normalizeQuaternion(input.orientationBodyToWorld)),
    angularVelocityBodyRadS:Object.freeze(vector(input.angularVelocityBodyRadS,3,'Angular velocity'))});
}
function checkedState(input){
  const q=vector(input.orientationBodyToWorld,4,'Quaternion');
  if(Math.abs(Math.hypot(...q)-1)>1e-8)throw new RangeError('State orientation must be a unit quaternion.');
  return createState(input);
}
export function airRelativeVelocityBody(state,windWorldMs){
  const s=checkedState(state),wind=vector(windWorldMs,3,'Wind');
  return worldToBody(s.orientationBodyToWorld,s.velocityWorldMs.map((v,i)=>v-wind[i]));
}
export function loadAtPoint(forceBodyN,offsetBodyM){
  const force=vector(forceBodyN,3,'Force'),offset=vector(offsetBodyM,3,'Offset from centre of mass');
  return {forceBodyN:force,momentBodyNm:cross(offset,force)};
}
export function combineMassProperties(components){
  if(!Array.isArray(components)||!components.length)throw new RangeError('At least one component is required.');
  const parts=components.map(p=>{
    if(!(finite(p.massKg,'Component mass')>0))throw new RangeError('Component mass must be positive.');
    return {mass:p.massKg,cg:vector(p.cgBodyM,3,'Component centre'),inertia:physicalInertia(p.inertiaBodyKgM2,true)};
  });
  const massKg=parts.reduce((s,p)=>s+p.mass,0);
  finite(massKg,'Combined mass');
  const cgBodyM=[0,1,2].map(i=>parts.reduce((s,p)=>s+(p.mass/massKg)*p.cg[i],0));
  const inertia=Array.from({length:3},()=>[0,0,0]);
  for(const p of parts){
    const r=p.cg.map((v,i)=>v-cgBodyM[i]),r2=dot(r,r);
    for(let i=0;i<3;i++)for(let j=0;j<3;j++)inertia[i][j]+=p.inertia[i][j]+p.mass*((i===j?r2:0)-r[i]*r[j]);
  }
  return {massKg,cgBodyM,inertiaBodyKgM2:createRigidBody({massKg,inertiaBodyKgM2:inertia}).inertiaBodyKgM2};
}
function loadsChecked(loads){
  return {forceBodyN:vector(loads?.forceBodyN,3,'Body force'),forceWorldN:vector(loads?.forceWorldN,3,'World force'),momentBodyNm:vector(loads?.momentBodyNm,3,'Body moment')};
}
function pack(s){return [...s.positionWorldM,...s.velocityWorldMs,...s.orientationBodyToWorld,...s.angularVelocityBodyRadS];}
function unpack(y,timeS){return {timeS,positionWorldM:y.slice(0,3),velocityWorldMs:y.slice(3,6),orientationBodyToWorld:y.slice(6,10),angularVelocityBodyRadS:y.slice(10,13)};}
function derivative(body,y,loads){
  const q=y.slice(6,10),omega=y.slice(10,13),l=loadsChecked(loads);
  const force=add(rotate(normalizeQuaternion(q),l.forceBodyN),l.forceWorldN);
  const momentum=mv(body.inertiaBodyKgM2,omega);
  const alpha=mv(body.inverseInertia,add(l.momentBodyNm,scale(cross(omega,momentum),-1)));
  const result=[...y.slice(3,6),...scale(force,1/body.massKg),...scale(product(q,[0,...omega]),.5),...alpha];
  if(!result.every(Number.isFinite))throw new RangeError('Nonfinite state derivative.');
  return result;
}
export function rigidBodyDerivative(body,state,loads){
  requireBody(body);const s=checkedState(state),d=derivative(body,pack(s),loads);
  return {positionWorldDotMs:d.slice(0,3),velocityWorldDotMs2:d.slice(3,6),quaternionDotPerS:d.slice(6,10),angularVelocityBodyDotRadS2:d.slice(10,13)};
}
const zeroLoads=()=>({forceBodyN:[0,0,0],forceWorldN:[0,0,0],momentBodyNm:[0,0,0]});
export function stepRigidBody(body,state,dtS,loads=zeroLoads){
  requireBody(body);const initial=checkedState(state);
  if(!Number.isFinite(dtS)||dtS<=0||dtS>.1)throw new RangeError('Time step must be positive and no more than 0.1 s.');
  if(typeof loads!=='function')throw new TypeError('Loads must be a pure function of stage state.');
  const end=initial.timeS+dtS;
  if(!Number.isFinite(end)||end<=initial.timeS)throw new RangeError('Time step cannot advance time at this magnitude.');
  const y=pack(initial),offset=(k,h)=>add(y,scale(k,h));
  const evaluate=(value,time)=>derivative(body,value,loads(createState(unpack(value,time))));
  const a=evaluate(y,initial.timeS),b=evaluate(offset(a,dtS/2),initial.timeS+dtS/2);
  const c=evaluate(offset(b,dtS/2),initial.timeS+dtS/2),d=evaluate(offset(c,dtS),end);
  return createState(unpack(y.map((v,i)=>v+dtS*(a[i]+2*b[i]+2*c[i]+d[i])/6),end));
}
export function invariants(body,state){
  requireBody(body);const s=checkedState(state),w=s.angularVelocityBodyRadS,h=mv(body.inertiaBodyKgM2,w);
  return {rotationalEnergyJ:.5*dot(w,h),angularMomentumWorldKgM2S:bodyToWorld(s.orientationBodyToWorld,h),
    translationalEnergyJ:.5*body.massKg*dot(s.velocityWorldMs,s.velocityWorldMs)};
}
