import {envelopeWireframe} from './preview/replay-model.js';

const subtract = (a,b) => a.map((value,i) => value-b[i]);
const dot = (a,b) => a.reduce((sum,value,i) => sum+value*b[i],0);
const cross = ([x,y,z],[a,b,c]) => [y*c-z*b,z*a-x*c,x*b-y*a];
const normal = vector => vector.map(value => value/Math.hypot(...vector));
const near = .15;
export const forceColors = Object.freeze({
  lift:'#8edbfa', drag:'#f9aa87', side:'#e0b1ff',
  thrust:'#a8f18d', weight:'#ffdc81', wheels:'#f6aacf',
});

export function drawScene(canvas,{run,sample,overview,yaw,elevation,showForces}) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  const scale = Math.min(2,devicePixelRatio||1);
  const pixelWidth = Math.round(width*scale);
  const pixelHeight = Math.round(height*scale);
  if (canvas.width!==pixelWidth) canvas.width = pixelWidth;
  if (canvas.height!==pixelHeight) canvas.height = pixelHeight;
  const ctx = canvas.getContext('2d');
  ctx.setTransform(scale,0,0,scale,0,0);
  ctx.fillStyle = '#0b1718';
  ctx.fillRect(0,0,width,height);
  if (!run||!width||!height) return;

  const {state} = sample;
  const {trace} = run;
  const extent = trace.at(-1).state.positionWorldM[0];
  const aim = overview ? [extent*.49,0,-7] : state.positionWorldM.map((value,i) => value+(i===0?1:0));
  const distance = overview ? extent*Math.max(.85,height/width*1.05) : 4.5;
  const direction = [Math.cos(yaw)*Math.cos(elevation),Math.sin(yaw)*Math.cos(elevation),-Math.sin(elevation)];
  const eye = aim.map((value,i) => value+distance*direction[i]);
  const forward = normal(subtract(aim,eye));
  const right = normal(cross(forward,[0,0,-1]));
  const up = cross(right,forward);
  const focal = Math.min(width,height);
  const depth = point => dot(subtract(point,eye),forward);
  const project = point => {
    const v = subtract(point,eye);
    const d = dot(v,forward);
    return [width/2+focal*dot(v,right)/d,height/2-focal*dot(v,up)/d];
  };
  function intersection(a,b,da,db) {
    const f = (near-da)/(db-da);
    return a.map((value,i) => value+f*(b[i]-value));
  }
  function line(a,b,color,weight=1) {
    const da = depth(a);
    const db = depth(b);
    if (da<near&&db<near) return;
    if (da<near) a = intersection(a,b,da,db);
    if (db<near) b = intersection(a,b,da,db);
    ctx.beginPath();
    ctx.moveTo(...project(a));
    ctx.lineTo(...project(b));
    ctx.strokeStyle = color;
    ctx.lineWidth = weight;
    ctx.stroke();
  }
  function surface(points,color) {
    const visible = [];
    for (const [i,a] of points.entries()) {
      const b = points[(i+1)%points.length];
      const da = depth(a);
      const db = depth(b);
      if (da>=near) visible.push(a);
      if ((da>=near)!==(db>=near)) visible.push(intersection(a,b,da,db));
    }
    if (visible.length<3) return;
    ctx.beginPath();
    ctx.moveTo(...project(visible[0]));
    for (const point of visible.slice(1)) ctx.lineTo(...project(point));
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  const {runway,obstacles:[obstacle]} = run.site;
  const {startM,endM,halfWidthM} = runway;
  const gridStart = overview ? -20 : Math.floor((state.positionWorldM[0]-45)/5)*5;
  const gridEnd = overview ? Math.ceil((extent+15)/10)*10 : gridStart+100;
  for (let x=gridStart;x<=gridEnd;x+=overview?10:5) line([x,-25,0],[x,25,0],'#253c3a');
  for (let y=-25;y<=25;y+=5) line([gridStart,y,0],[gridEnd,y,0],'#253c3a');
  surface([[startM,-halfWidthM,0],[endM,-halfWidthM,0],[endM,halfWidthM,0],[startM,halfWidthM,0]],'#273a35');
  for (const y of [-halfWidthM,halfWidthM]) {
    line([startM,y,0],[endM,y,0],'#9cae9f',1.25);
    line([endM,y,0],[extent+5,y,0],'#536c64',1);
  }
  for (const x of [startM,endM]) line([x,-halfWidthM,0],[x,halfWidthM,0],'#9cae9f',1.25);
  for (let x=0;x<endM;x+=5) line([x,0,0],[Math.min(x+2.5,endM),0,0],'#a3ac96',1.2);

  const [x0,y0,z0] = obstacle.minWorldM;
  const [x1,y1,z1] = obstacle.maxWorldM;
  const obstacleColor = sample.timeS>=run.obstaclePassedS?'#c9ef65':'#ffd17e';
  surface([[x0,y0,z0],[x0,y1,z0],[x0,y1,z1],[x0,y0,z1]],'#b8762826');
  for (const x of [x0,x1]) {
    for (const y of [y0,y1]) line([x,y,z0],[x,y,z1],obstacleColor);
    for (const z of [z0,z1]) line([x,y0,z],[x,y1,z],obstacleColor);
  }
  for (const y of [y0,y1]) for (const z of [z0,z1]) line([x0,y,z],[x1,y,z],obstacleColor);
  let previous = trace[0];
  for (let i=4;i<trace.length;i+=4) {
    const point = trace[i];
    if (point.timeS>sample.timeS) break;
    line(previous.state.positionWorldM,point.state.positionWorldM,'#79c6ff',1.4);
    previous = point;
  }
  line(previous.state.positionWorldM,state.positionWorldM,'#79c6ff',1.4);
  for (const edge of envelopeWireframe(run.envelope,state)) {
    const color = edge.part.includes('propeller')?'#ffd17e':edge.part.includes('wheel')?'#d2e6dd':'#c9ef65';
    line(edge.a,edge.b,color,1.45);
  }
  if (showForces && !overview) {
    const origin = state.positionWorldM;
    for (const [name,color] of Object.entries(forceColors)) {
      const force = sample.forcesWorldN[name];
      const tip = origin.map((value,i)=>value+.05*force[i]);
      if (depth(origin)<=near||depth(tip)<=near) continue;
      const a = project(origin), b = project(tip);
      const angle = Math.atan2(b[1]-a[1],b[0]-a[0]);
      const head = Math.min(7,Math.hypot(b[0]-a[0],b[1]-a[1])*.38);
      if (head<.7) continue;
      line(origin,tip,color,2);
      ctx.beginPath();
      ctx.moveTo(...b);
      for (const turn of [-.5,.5]) ctx.lineTo(b[0]-head*Math.cos(angle+turn),b[1]-head*Math.sin(angle+turn));
      ctx.fillStyle = color;
      ctx.fill();
    }
  }
  if (overview && depth(state.positionWorldM)>near) {
    const [x,y] = project(state.positionWorldM);
    ctx.beginPath();
    ctx.arc(x,y,3,0,2*Math.PI);
    ctx.fillStyle = '#c9ef65';
    ctx.fill();
  }
}
