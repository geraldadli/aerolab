// Software 3D renderer: perspective projection, depth-sorted aircraft meshes.
// All positions/pitch come from the calculated trajectory; no new flight physics.
import {flightForces} from './flight-physics.js';
export function sampleFlight(trace,time){
  if(!trace.length)return null;
  if(time<=trace[0].timeS)return trace[0];
  for(let i=1;i<trace.length;i++)if(trace[i].timeS>=time){
    const a=trace[i-1],b=trace[i],f=(time-a.timeS)/(b.timeS-a.timeS);
    return Object.fromEntries(Object.keys(a).map(k=>[k,a[k]+(b[k]-a[k])*f]));
  }
  return trace.at(-1);
}
export function createFlightScene(canvas,status){
  const ctx=canvas.getContext('2d');let last,yaw=.65,elevation=.38,zoom=1,mode='follow',drag,showForces=true;
  const paint=()=>{if(last)render(...last);};
  canvas.addEventListener('pointerdown',e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId);});
  canvas.addEventListener('pointermove',e=>{if(!drag)return;yaw+=(e.clientX-drag[0])*.008;elevation=Math.max(.08,Math.min(1.25,elevation+(e.clientY-drag[1])*.006));drag=[e.clientX,e.clientY];paint();});
  const release=()=>drag=null;canvas.addEventListener('pointerup',release);canvas.addEventListener('pointercancel',release);
  canvas.addEventListener('keydown',e=>{if(!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key))return;e.preventDefault();yaw+=e.key==='ArrowLeft'?-.12:e.key==='ArrowRight'?.12:0;elevation=Math.max(.08,Math.min(1.25,elevation+(e.key==='ArrowUp'?.08:e.key==='ArrowDown'?-.08:0)));paint();});
  new ResizeObserver(paint).observe(canvas);
  function render(run,baseline,data,time,options={}){
    last=[run,baseline,data,time,options];
    const {originalData=data,view='both'}=options;
    const empty={timeS:0,distanceM:0,heightM:0,pitchDeg:0,alphaDeg:0,elevatorDeg:0,airspeedMs:Math.abs(run.conditions.headwindMs),groundspeedMs:0};
    const selected=sampleFlight(run.takeoff.trace,time)||empty;
    const original=baseline?(sampleFlight(baseline.takeoff.trace,time)||empty):null;
    const p=view==='original'&&original?original:selected;
    const shownRun=view==='original'&&baseline?baseline:run, shownData=view==='original'?originalData:data;
    const selectedLane=view==='both'&&baseline?2.6:0, originalLane=view==='both'?-2.6:0;
    const lane=view==='original'?originalLane:selectedLane;
    const width=canvas.clientWidth,height=canvas.clientHeight,dpr=Math.min(2,devicePixelRatio||1);
    if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);}
    ctx.setTransform(dpr,0,0,dpr,0,0);
    const extent=Math.max(60,run.takeoff.trace.at(-1)?.distanceM||0,baseline?.takeoff.trace.at(-1)?.distanceM||0);
    const both=view==='both'&&original;
    const separation=both?Math.hypot(selected.distanceM-original.distanceM,selected.heightM-original.heightM):0;
    const target=mode==='follow'?[both?(selected.distanceM+original.distanceM)/2:p.distanceM,0,(both?(selected.heightM+original.heightM)/2:p.heightM)*.65+2]:[extent*.45,0,6];
    const distance=(mode==='follow'?Math.max(27,separation*1.4+22):extent*.85+24)/zoom;
    const cy=Math.cos(yaw),sy=Math.sin(yaw),ce=Math.cos(elevation),se=Math.sin(elevation);
    const project=v=>{const x=v[0]-target[0],y=v[1]-target[1],z=v[2]-target[2];const depth=distance+ce*(sy*x+cy*y)-se*z;return [width/2+(cy*x-sy*y)*height*.95/depth,height*.53-(se*(sy*x+cy*y)+ce*z)*height*.95/depth,depth];};
    const sky=ctx.createLinearGradient(0,0,0,height);sky.addColorStop(0,'#071313');sky.addColorStop(1,'#172b23');ctx.fillStyle=sky;ctx.fillRect(0,0,width,height);
    const faces=[];
    const polygon=(vertices,color)=>{const clipped=[];for(let i=0;i<vertices.length;i++){const a=vertices[i],b=vertices[(i+1)%vertices.length],da=project(a)[2],db=project(b)[2];if(da>=1)clipped.push(a);if((da>=1)!==(db>=1)){const f=(1-da)/(db-da);clipped.push(a.map((v,k)=>v+(b[k]-v)*f));}}if(clipped.length<3)return;const points=clipped.map(project);faces.push({points,color,depth:points.reduce((s,p)=>s+p[2],0)/points.length});};
    const line=(vertices,color,lineWidth=1,dashed=false)=>{ctx.beginPath();for(let i=1;i<vertices.length;i++){let a=vertices[i-1],b=vertices[i],da=project(a)[2],db=project(b)[2];if(da<1&&db<1)continue;if(da<1||db<1){const f=(1-da)/(db-da),cut=a.map((v,k)=>v+(b[k]-v)*f);if(da<1)a=cut;else b=cut;}const pa=project(a),pb=project(b);ctx.moveTo(pa[0],pa[1]);ctx.lineTo(pb[0],pb[1]);}ctx.strokeStyle=color;ctx.lineWidth=lineWidth;ctx.setLineDash(dashed?[5,5]:[]);ctx.stroke();ctx.setLineDash([]);};
    const label=(pos,text,color='#8fa89a')=>{const a=project(pos);if(a[2]<1)return;ctx.font='10px Consolas, monospace';ctx.fillStyle=color;ctx.fillText(text,a[0]+5,a[1]-5);};
    // Ground and runway, in metres, with equal horizontal and vertical scales.
    polygon([[-30,-70,0],[extent+60,-70,0],[extent+60,70,0],[-30,70,0]],'#10211b');
    polygon([[-8,-2.8,.02],[extent+25,-2.8,.02],[extent+25,2.8,.02],[-8,2.8,.02]],'#24352e');
    const flush=()=>{faces.sort((a,b)=>b.depth-a.depth).forEach(face=>{ctx.beginPath();face.points.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));ctx.closePath();ctx.fillStyle=face.color;ctx.fill();ctx.strokeStyle='#a6d8bb33';ctx.lineWidth=.7;ctx.stroke();});faces.length=0;};
    flush();
    // World-space survey grid: its spacing remains ten metres while orbiting.
    for(let x=-30;x<=extent+60;x+=10)line([[x,-70,.025],[x,70,.025]],'#315242',.6);
    for(let y=-70;y<=70;y+=10)line([[-30,y,.025],[extent+60,y,.025]],'#315242',.6);
    line([[-8,-2.8,.06],[extent+25,-2.8,.06]],'#a3c7ab',1);
    line([[-8,2.8,.06],[extent+25,2.8,.06]],'#a3c7ab',1);
    for(let x=0;x<=extent+20;x+=10){line([[x,-2.8,.05],[x,2.8,.05]],'#789a8066');label([x,-3,0],`${x} m`);if(x%20===0)line([[x,0,.06],[x+4,0,.06]],'#b5d5bb',2);}
    const obstacle=run.conditions.availableDistanceM;
    line([[obstacle,-4,0],[obstacle,-4,15],[obstacle,4,15],[obstacle,4,0]],'#ffd17e',2,true);label([obstacle,4,15],'15 m obstacle','#ffd17e');
    const color='#83e9ac';
    if(view!=='original')line(run.takeoff.trace.map(t=>[t.distanceM,selectedLane,t.heightM+.22]),color,2);
    if(baseline&&view!=='optimized')line(baseline.takeoff.trace.map(t=>[t.distanceM,originalLane,t.heightM+.22]),'#8fc7ff',2,true);
    function aircraft(frame,body,wing,model,lane){
      const angle=frame.pitchDeg*Math.PI/180,ca=Math.cos(angle),sa=Math.sin(angle),scale=2.5;
      const point=([x,y,z])=>{const forward=-(x-model.cgM[0])*scale,up=(z-model.cgM[2])*scale;return [frame.distanceM+forward*ca-up*sa,lane+y*scale,frame.heightM+.5+forward*sa+up*ca];};
      const poly=(vs,col)=>polygon(vs.map(point),col);
      const sections=model.geometry.fuselage;
      for(let i=1;i<sections.length;i++)for(let k=0;k<10;k++){
        const [x0,r0]=sections[i-1],[x1,r1]=sections[i],a=k*Math.PI/5,b=(k+1)*Math.PI/5;
        poly([[x0,r0*Math.cos(a),r0*Math.sin(a)-.02],[x1,r1*Math.cos(a),r1*Math.sin(a)-.02],[x1,r1*Math.cos(b),r1*Math.sin(b)-.02],[x0,r0*Math.cos(b),r0*Math.sin(b)-.02]],k<5?body:wing);
      }
      for(const key of ['wing','horizontalTail'])for(const side of [-1,1]){
        const [r,t]=model.geometry[key];poly([[r[0],0,r[2]],[t[0],side*t[1],t[2]],[t[0]+t[3],side*t[1],t[2]],[r[0]+r[3],0,r[2]]],wing);
      }
      const [r,t]=model.geometry.verticalTail;poly([[r[0],0,r[2]],[t[0],0,t[2]],[t[0]+t[3],0,t[2]],[r[0]+r[3],0,r[2]]],body);
      // Main gear and nose wheel, schematic; propeller is a translucent swept disk.
      for(const y of [-.13,.13])poly([[.17,y-.025,-.08],[.17,y+.025,-.08],[.17,y+.025,-.19],[.17,y-.025,-.19]],'#283c3c');
      poly(Array.from({length:16},(_,i)=>[-.46,.1524*Math.cos(i*Math.PI/8),.1524*Math.sin(i*Math.PI/8)]),'#97bccb88');
    }
    if(original&&view!=='optimized')aircraft(original,'#d1e8ff','#7bacd9',originalData.model,originalLane);
    if(view!=='original')aircraft(selected,'#e2f8db',color,data.model,selectedLane);flush();
    const ended=r=>!r.takeoff.trace.length?' · no flight':time>=r.takeoff.trace.at(-1).timeS?(r.takeoff.ok?' · complete':' · stopped'):'';
    if(view!=='original')label([selected.distanceM,selectedLane,selected.heightM+2.1],'SELECTED'+ended(run),color);
    if(original&&view!=='optimized')label([original.distanceM,originalLane,original.heightM+3.5],'ORIGINAL'+ended(baseline),'#8fc7ff');
    const forceColors={Lift:'#82bcff',Drag:'#ffb26c',Thrust:'#83e9ac',Weight:'#cfafff'};
    const forces=flightForces(shownData,shownRun.conditions,p).map(force=>({...force,color:forceColors[force.name]||force.color}));
    const readout=document.getElementById('force-readout');
    document.querySelector('.force-scale').textContent='Same scale for all arrows · 10 N = 1.8 scene metres · '+(view==='original'?'original':'selected')+' design';
    readout.replaceChildren(...forces.map(force=>{const chip=document.createElement('span');chip.style.setProperty('--force-color',force.color);chip.textContent=`${force.name} ${force.newtons.toFixed(1)} N`;return chip;}));
    document.getElementById('force-note').textContent=(view==='original'?'Original':'Selected')+' forces · '+(p.timeS<(shownRun.takeoff.liftoff?.timeS??Infinity)?'Runway support and friction also act on the ground.':'Lift is across the airflow; thrust follows the nose.');
    if(showForces){
      // All four use a fixed shared scale, never normalized independently.
      // Overlay vectors at the centre of gravity, including through the runway.
      const origin=[p.distanceM,lane,p.heightM+.5],a=project(origin);
      for(const force of forces){
        const end=origin.map((v,i)=>v+force.vector[i]*.18),b=project(end);
        if(a[2]<1||b[2]<1)continue;
        const dx=b[0]-a[0],dy=b[1]-a[1],length=Math.hypot(dx,dy);
        if(length<=1)continue; // Zero/tiny forces remain readable in the legend.
        ctx.strokeStyle=force.color;ctx.fillStyle=force.color;ctx.lineWidth=3;
        if(length>1){ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();const ux=dx/length,uy=dy/length,head=Math.min(9,length*.4);ctx.beginPath();ctx.moveTo(b[0],b[1]);ctx.lineTo(b[0]-ux*head-uy*head*.5,b[1]-uy*head+ux*head*.5);ctx.lineTo(b[0]-ux*head+uy*head*.5,b[1]-uy*head-ux*head*.5);ctx.closePath();ctx.fill();}
        // Lift/weight and thrust/drag labels use opposite sides to avoid collisions.
        const text=`${force.name} ${force.newtons.toFixed(1)} N`;ctx.font='600 11px Consolas, monospace';
        const horizontal=force.name==='Thrust'||force.name==='Drag';
        const tx=Math.max(6,Math.min(width-ctx.measureText(text).width-8,b[0]+(dx<0?-ctx.measureText(text).width-10:10)));
        const ty=Math.max(44,Math.min(height-10,b[1]+(horizontal?18:dy<0?-10:20)));
        ctx.strokeStyle='#081310';ctx.lineWidth=4;ctx.strokeText(text,tx,ty);ctx.fillText(text,tx,ty);
      }
    }
    const w=run.conditions.headwindMs;
    if(w!==0){const from=p.distanceM+(w>0?10:-10),to=from+(w>0?-6:6);line([[from,-5,3],[to,-5,3]],'#85c7dc',3);line([[to+(w>0?1:-1),-5.5,3],[to,-5,3],[to+(w>0?1:-1),-4.5,3]],'#85c7dc',2);}
    const phase=!shownRun.takeoff.trace.length?'NO SUPPORTED FLIGHT':time>=shownRun.takeoff.trace.at(-1).timeS?(shownRun.takeoff.ok?'COMPLETE':'STOPPED'):time<(shownRun.takeoff.rotation?.timeS??Infinity)?'GROUND ROLL':time<(shownRun.takeoff.liftoff?.timeS??Infinity)?'ROTATING':'CLIMBING';
    status.textContent=`${phase} · ${p.heightM.toFixed(1)} m high · ${p.groundspeedMs.toFixed(1)} m/s ground speed`;
    // Readouts report the visible aircraft at the playback time, never live telemetry.
    ctx.fillStyle='#091310dd';ctx.fillRect(0,0,width,48);ctx.fillRect(0,height-51,width,51);
    ctx.fillStyle='#c9ef65';ctx.font='10px Consolas, monospace';
    ctx.fillText('SIM / '+(view==='original'?'ORIGINAL':'SELECTED')+' / '+phase,14,19);
    ctx.fillStyle='#a9c0b2';ctx.font='9px Consolas, monospace';
    ctx.fillText(`${run.conditions.temperatureC}°C  /  FIELD ${run.conditions.altitudeM} m  /  WIND ${w} m/s  /  +${run.conditions.payloadKg} kg`,14,36);
    const telemetry=[['HEIGHT',p.heightM.toFixed(1)+' m'],['AIR SPEED',p.airspeedMs.toFixed(1)+' m/s'],['TIME',p.timeS.toFixed(1)+' s']];
    telemetry.forEach(([name,value],i)=>{const x=14+i*(width/3);ctx.fillStyle='#91a99c';ctx.font='9px Consolas, monospace';ctx.fillText(name,x,height-33);ctx.fillStyle='#dbf3df';ctx.font='16px Consolas, monospace';ctx.fillText(value,x,height-12);});
    ctx.strokeStyle='#779783';ctx.lineWidth=1;
    for(const [x,y,dx,dy] of [[8,55,1,1],[width-8,55,-1,1],[8,height-59,1,-1],[width-8,height-59,-1,-1]]){ctx.beginPath();ctx.moveTo(x+dx*14,y);ctx.lineTo(x,y);ctx.lineTo(x,y+dy*14);ctx.stroke();}

  }
  return {render,setForces(value){showForces=value;paint();},setCamera(value){mode=value;paint();},zoom(delta){zoom=Math.max(.5,Math.min(2.5,zoom*delta));paint();},reset(){yaw=.65;elevation=.38;zoom=1;paint();}};
}
