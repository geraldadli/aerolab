import {sampleAtTime,envelopeWireframe} from './replay-model.js';
import {sitePresentation} from './site-presenter.js';
const el=id=>document.getElementById(id),canvas=el('scene'),ctx=canvas.getContext('2d');
let run,time=0,playing=false,last=0,yaw=-.75,elevation=.3,drag=null,siteResult=null,siteWorker,requestId=0,siteTimer;
const siteSettings=()=>({runway:{startM:-2,endM:Number(el('runway-end').value),halfWidthM:Number(el('runway-width').value)/2},obstacles:[{id:'departure-obstacle',minWorldM:[Number(el('obstacle-distance').value),-4,-Number(el('obstacle-height').value)],maxWorldM:[Number(el('obstacle-distance').value)+2,4,0]}]});
const lastIndex=()=>sitePresentation(siteResult,run.trace.length).maxIndex;
const endTime=()=>run.trace[lastIndex()].timeS;
function checkSite(){
  if(!run)return;
  const id=++requestId;clearTimeout(siteTimer);playing=false;siteResult=null;el('play').textContent='Play';el('play').disabled=true;el('time').disabled=true;
  el('site-status').textContent='CHECKING SITE';el('site-status').className='pending';el('site-detail').textContent='Checking every component between recorded poses…';
  for(const key of ['runway-end','runway-width','obstacle-distance','obstacle-height'])el(`${key}-value`).textContent=`${el(key).value} m`;
  siteTimer=setTimeout(()=>siteWorker.postMessage({id,settings:siteSettings()}),150);draw();
}
const sub=(a,b)=>a.map((v,i)=>v-b[i]),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>a.map(v=>v/Math.hypot(...a));
function draw(){
  if(!run)return;
  const sample=sampleAtTime(run.trace,time),s=sample.state,c=sample.clearance,mode=el('camera').value;
  const width=canvas.clientWidth,height=canvas.clientHeight,dpr=Math.min(2,devicePixelRatio||1);
  canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);ctx.fillStyle='#0c151c';ctx.fillRect(0,0,width,height);
  const target=mode==='overview'?[run.trace.at(-1).state.positionWorldM[0]/2,0,-7]:s.positionWorldM;
  const distance=mode==='overview'?Math.max(130,run.trace.at(-1).state.positionWorldM[0]*.85):mode==='inspect'?3.5:12;
  const camera=target.map((v,i)=>v+distance*[Math.cos(yaw)*Math.cos(elevation),Math.sin(yaw)*Math.cos(elevation),-Math.sin(elevation)][i]);
  const forward=unit(sub(target,camera)),right=unit(cross(forward,[0,0,-1])),up=cross(right,forward),focal=Math.min(width,height)*1.05;
  const project=p=>{const v=sub(p,camera),depth=dot(v,forward);return depth>.05?[width/2+focal*dot(v,right)/depth,height/2-focal*dot(v,up)/depth]:null;};
  function line(a,b,color,widthPx=1){const p=project(a),q=project(b);if(!p||!q)return;ctx.strokeStyle=color;ctx.lineWidth=widthPx;ctx.beginPath();ctx.moveTo(...p);ctx.lineTo(...q);ctx.stroke();}
  const x=mode==='overview'?80:Math.floor(s.positionWorldM[0]/10)*10,span=mode==='overview'?120:30;
  for(let i=-span;i<=span;i+=10){line([x+i,-20,0],[x+i,20,0],'#253744');line([x-span,i/3,0],[x+span,i/3,0],'#253744');}
  line([x-span,0,0],[x+span,0,0],'#77838c',2);
  for(let i=-span;i<=span;i+=10)line([x+i,-10,-15],[x+i,10,-15],'#6f5728');
  for(const y of [-10,0,10])line([x-span,y,-15],[x+span,y,-15],'#6f5728');
  const settings=siteSettings(),r=settings.runway,obstacle=settings.obstacles[0],siteTone=sitePresentation(siteResult,run.trace.length).tone;
  const boundaryColor=siteResult?.failure?.boundary?'#fb7185':'#9aabba',obstacleColor=siteTone==='bad'?'#fb7185':siteTone==='good'?'#b6f35c':'#fbbf24';
  for(const y of [-r.halfWidthM,r.halfWidthM]){line([r.startM,y,0],[r.endM,y,0],boundaryColor,2);line([r.endM,y,0],[Math.max(r.endM+10,175),y,0],'#526b7d');}
  for(const xx of [r.startM,r.endM])line([xx,-r.halfWidthM,0],[xx,r.halfWidthM,0],boundaryColor,2);
  for(let axis=0;axis<3;axis++)for(const a of [0,1])for(const b of [0,1]){
    const others=[0,1,2].filter(i=>i!==axis),p=[...obstacle.minWorldM],q=[...p];
    p[others[0]]=q[others[0]]=a?obstacle.maxWorldM[others[0]]:obstacle.minWorldM[others[0]];
    p[others[1]]=q[others[1]]=b?obstacle.maxWorldM[others[1]]:obstacle.minWorldM[others[1]];q[axis]=obstacle.maxWorldM[axis];line(p,q,obstacleColor,2);
  }
  for(let i=5;i<run.trace.length;i+=5)line(run.trace[i-5].state.positionWorldM,run.trace[i].state.positionWorldM,i<=lastIndex()&&run.trace[i].timeS<=sample.timeS?'#6bbaff':'#253b4e',1.5);
  for(const edge of envelopeWireframe(run.envelope,s))line(edge.a,edge.b,edge.part.includes('propeller')?'#fbbf24':edge.part.includes('wheel')?'#a7b5c0':'#b6f35c',mode==='overview'?1:1.5);
  line(c.lowestPointWorldM,[c.lowestPointWorldM[0],c.lowestPointWorldM[1],-15],c.cleared?'#b6f35c':'#fbbf24');
  const low=project(c.lowestPointWorldM);if(low){ctx.fillStyle=c.cleared?'#b6f35c':'#fbbf24';ctx.beginPath();ctx.arc(...low,4,0,Math.PI*2);ctx.fill();}
  el('lowest').textContent=`${c.minimumHeightM.toFixed(2)} m`;el('margin').textContent=`${c.marginM>=0?'+':''}${c.marginM.toFixed(2)} m`;
  el('lowest').className=el('margin').className=`value ${c.cleared?'good':'pending'}`;
  el('speed').textContent=`${sample.airspeedMs.toFixed(2)} m/s`;el('cg').textContent=`${c.cgHeightM.toFixed(2)} m`;
  el('clock').textContent=`${sample.timeS.toFixed(2)} s`;el('time').value=run.trace.indexOf(sample);
  const final=sample===run.trace.at(-1),sustained=run.sustained&&sample.timeS>=run.sustained.timeS;
  const stopped=siteResult?.failure&&sample===run.trace[lastIndex()];
  el('status').textContent=stopped?'SITE LIMIT · REPLAY STOPPED':final&&run.ok?'CLIMB CHECKPOINT PASSED':c.cleared?'15 M REACHED · HOLDING':sustained?'SUSTAINED CLIMB':sample.phase==='climb'?'CLIMBING':sample.phase.toUpperCase();
  el('status').className=stopped?'bad':final&&run.ok?'good':'pending';
  el('detail').textContent=`Lowest bound: ${c.limitingPart.replaceAll('-',' ')} · Forward ${s.positionWorldM[0].toFixed(1)} m · Sideways ${s.positionWorldM[1].toFixed(2)} m`;
}
el('play').onclick=()=>{if(time>=endTime())time=0;playing=!playing;el('play').textContent=playing?'Pause':'Play';};
el('reset').onclick=()=>{time=0;playing=false;el('play').textContent='Play';draw();};
el('time').oninput=()=>{time=run.trace[Number(el('time').value)].timeS;playing=false;el('play').textContent='Play';draw();};
el('camera').onchange=draw;
canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);};
canvas.onpointermove=e=>{if(!drag)return;yaw+=(e.clientX-drag[0])*.006;elevation=Math.max(.08,Math.min(1.2,elevation+(e.clientY-drag[1])*.006));drag=[e.clientX,e.clientY];draw();};
canvas.onpointerup=canvas.onpointercancel=()=>drag=null;
canvas.onkeydown=e=>{if(!e.key.startsWith('Arrow'))return;e.preventDefault();yaw+=e.key==='ArrowLeft'?-.1:e.key==='ArrowRight'?.1:0;elevation=Math.max(.08,Math.min(1.2,elevation+(e.key==='ArrowUp'?.1:e.key==='ArrowDown'?-.1:0)));draw();};
new ResizeObserver(draw).observe(canvas);
function frame(now){if(playing&&run){time=Math.min(endTime(),time+Math.min(.1,(now-last)/1000));if(time>=endTime()){playing=false;el('play').textContent='Play';}draw();}last=now;requestAnimationFrame(frame);}requestAnimationFrame(frame);
try{const response=await fetch('/preview/climb-replay.json');if(!response.ok)throw new Error('Missing verification export.');run=await response.json();if(!run.ok||run.schemaVersion!==1)throw new Error('Replay has not passed verification.');
  el('time').max=run.trace.length-1;el('time').step='1';el('reset').disabled=false;
  siteWorker=new Worker('/preview/site-worker.js',{type:'module'});siteWorker.postMessage({type:'initialize',run});
  const workerFailure=message=>{siteResult=null;playing=false;el('play').disabled=true;el('time').disabled=true;el('site-status').textContent='SITE CHECK UNAVAILABLE';el('site-status').className='bad';el('site-detail').textContent=message;};
  siteWorker.onerror=()=>workerFailure('The site worker failed. Reload to retry.');
  siteWorker.onmessage=({data})=>{
    if(data.id!==requestId)return;if(data.error){workerFailure(data.error);return;}
    siteResult=data.assessment;const p=sitePresentation(siteResult,run.trace.length),f=siteResult.failure;
    time=Math.min(time,endTime());el('time').max=p.maxIndex;el('play').disabled=p.maxIndex===0;el('time').disabled=p.maxIndex===0;
    el('site-status').textContent=p.label;el('site-status').className=p.tone;
    el('site-detail').textContent=f?`${f.part?.replaceAll('-',' ')??'Aircraft'} · ${f.timeBracketS.map(t=>t.toFixed(4)).join('–')} s · ${siteResult.lastCertifiedIndex<0?'Initial pose violates the site. Playback disabled.':'Replay stops at the last accepted sample.'}`:
      siteResult.ok?`Whole aircraft past obstacle by ${siteResult.passages[0].timeBracketS[1].toFixed(2)} s · Minimum side margin ${siteResult.minimumLateralMarginM.toFixed(2)} m.`:'The recording ends before the whole aircraft completes this site. No pass claimed.';
    draw();
  };
  for(const key of ['runway-end','runway-width','obstacle-distance','obstacle-height'])el(key).oninput=checkSite;
  checkSite();
}catch(error){el('status').textContent=`REPLAY UNAVAILABLE · ${error.message}`;el('status').className='bad';}
