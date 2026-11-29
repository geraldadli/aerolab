import {bodyToWorld} from '../runtime/rigid-body.js';
export function sampleAtTime(trace,timeS){
  if(!trace.length||!Number.isFinite(timeS))throw new TypeError('Trace and finite replay time required.');
  let lo=0,hi=trace.length-1;
  while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(trace[mid].timeS<=timeS)lo=mid;else hi=mid-1;}
  return trace[lo]; // Exact accepted sample, not an invented interpolated pose.
}
export function pointInWorld(state,bodyPoint){
  return bodyToWorld(state.orientationBodyToWorld,bodyPoint).map((v,i)=>v+state.positionWorldM[i]);
}
export function envelopeWireframe(envelope,state){
  const lines=[];
  for(const p of envelope.parts){
    const local=offset=>offset.map((v,i)=>v+p.centerBodyM[i]);
    const edge=(a,b)=>lines.push({part:p.id,a:pointInWorld(state,local(a)),b:pointInWorld(state,local(b))});
    if(p.kind==='box'){
      for(let axis=0;axis<3;axis++)for(const a of [-1,1])for(const b of [-1,1]){
        const others=[0,1,2].filter(i=>i!==axis),v=[0,0,0];v[axis]=-p.halfSizeM[axis];v[others[0]]=a*p.halfSizeM[others[0]];v[others[1]]=b*p.halfSizeM[others[1]];
        const w=[...v];w[axis]*=-1;edge(v,w);
      }
    }else{
      const planes=p.kind==='disk'?[[1,2]]:[[0,1],[0,2],[1,2]];
      for(const axes of planes)for(let i=0;i<40;i++){
        const ring=j=>{const v=[0,0,0];v[axes[0]]=p.radiusM*Math.cos(j*Math.PI/20);v[axes[1]]=p.radiusM*Math.sin(j*Math.PI/20);return v;};
        if(p.kind==='disk')for(const x of [-p.halfThicknessM,p.halfThicknessM]){const a=ring(i),b=ring(i+1);a[0]=x;b[0]=x;edge(a,b);}
        else edge(ring(i),ring(i+1));
      }
    }
  }
  return lines;
}
