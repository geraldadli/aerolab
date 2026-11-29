import {sampleAtTime} from './preview/replay-model.js';
import {drawScene,forceColors} from './scene.js';

const byId = id => document.getElementById('trainer-'+id);
const canvas = byId('scene');
const wind = byId('wind');
const play = byId('play');
const scrub = byId('time');
const status = byId('flight-status');
const download = byId('download');
const arrows = byId('arrows');
const orientationFields = ['bank','pitch','heading'];
const forceFields = Object.keys(forceColors);
for (const field of forceFields) byId(field).style.setProperty('--force-color',forceColors[field]);
const stages = [...document.querySelectorAll('[data-phase]')];
const conditions = {calm:0,'from-left':.1,'from-right':-.1};
const phaseLabels = {ground:'Ground roll',rotation:'Rotation',liftoff:'Liftoff',climb:'Climb'};
const downloads = new Map();
let run, sample, elapsed=0, animation=0, selection=0, drag;
let yaw=1.05, elevation=.38;

function paint() {
  drawScene(canvas,{run,sample,yaw,elevation,overview:byId('camera').value==='overview',showForces:arrows.checked});
}

function setStatus(label,tone) {
  if (status.textContent!==label) status.textContent = label;
  status.dataset.tone = tone;
}

function pause() {
  cancelAnimationFrame(animation);
  animation = 0;
  play.textContent = 'Play takeoff';
}

function showSample(row) {
  sample = row;
  const last = run.trace.at(-1);
  const finished = sample===last;
  const passedObstacle = sample.timeS>=run.obstaclePassedS;
  scrub.value = run.trace.indexOf(sample);
  scrub.style.setProperty('--range',100*sample.timeS/last.timeS+'%');
  byId('clock').textContent = sample.timeS.toFixed(2)+' s';
  scrub.setAttribute('aria-valuetext',byId('clock').textContent);
  byId('speed').textContent = sample.airspeedMs.toFixed(2)+' m/s';
  const lowest = sample.clearance.minimumHeightM;
  byId('height').textContent = (Math.abs(lowest)<.005?0:lowest).toFixed(2)+' m';
  const offset = 100*sample.state.positionWorldM[1];
  byId('offset').textContent = Math.abs(offset)<.01?'0.00 cm':Math.abs(offset).toFixed(2)+' cm '+(offset>0?'R':'L');
  byId('obstacle').textContent = passedObstacle?'Passed':'Ahead';
  byId('obstacle').dataset.tone = passedObstacle?'pass':'pending';
  orientationFields.forEach((name,i)=>{
    const angle = sample.attitudeDeg[i];
    byId(name).textContent = `${(Math.abs(angle)<.005?0:angle).toFixed(2)}°`;
  });
  for (const name of forceFields) byId(name).textContent = `${Math.hypot(...sample.forcesWorldN[name]).toFixed(2)} N`;
  setStatus(finished?'Departure checks passed':phaseLabels[sample.phase],finished?'pass':'pending');
  const current = stages.findIndex(stage=>stage.dataset.phase===sample.phase);
  stages.forEach((stage,i)=>{
    stage.dataset.state = finished||i<current?'done':'pending';
    if (i===current&&!finished) stage.setAttribute('aria-current','step');
    else stage.removeAttribute('aria-current');
  });
  paint();
}

async function selectRun() {
  const request = ++selection;
  const key = wind.value;
  pause();
  run = undefined;
  sample = undefined;
  elapsed = 0;
  play.disabled = scrub.disabled = download.disabled = true;
  scrub.value = 0;
  scrub.style.setProperty('--range','0%');
  scrub.removeAttribute('aria-valuetext');
  byId('clock').textContent = '0.00 s';
  for (const field of ['speed','height','offset','obstacle',...orientationFields,...forceFields]) {
    byId(field).textContent = '—';
    byId(field).dataset.tone = 'pending';
  }
  for (const stage of stages) {
    stage.dataset.state = 'pending';
    stage.removeAttribute('aria-current');
  }
  byId('wind-indicator').textContent = '';
  setStatus('Loading takeoff…','pending');
  paint();
  try {
    if (!Object.hasOwn(conditions,key)) throw new Error('Unknown takeoff scenario.');
    if (!downloads.has(key)) downloads.set(key,fetch(new URL(key+'.json',import.meta.url)).then(async response=>{
      if (!response.ok) throw new Error('Takeoff recording unavailable.');
      const data = await response.json();
      if (data.schemaVersion!==1||data.windMs!==conditions[key]||!data.simulation||data.trace?.length<2||
          !data.trace.every(row=>row.attitudeDeg?.length===3&&forceFields.every(name=>row.forcesWorldN?.[name]?.length===3))||
          !(data.trace?.at(-1)?.timeS>=data.obstaclePassedS)) throw new Error('Unexpected takeoff recording.');
      return data;
    }).catch(error=>{downloads.delete(key);throw error;}));
    const loaded = await downloads.get(key);
    if (request!==selection) return;
    run = loaded;
    scrub.max = run.trace.length-1;
    byId('wind-indicator').textContent = run.windMs===0?'Calm air':`0.10 m/s from ${run.windMs>0?'left':'right'}`;
    showSample(run.trace[0]);
    play.disabled = scrub.disabled = download.disabled = false;
  } catch {
    if (request!==selection) return;
    run = undefined;
    paint();
    setStatus('Replay unavailable. Reload or open the Design & weather lab.','error');
  }
}

play.addEventListener('click',()=>{
  if (!run) return;
  if (animation) return pause();
  const end = run.trace.at(-1).timeS;
  if (elapsed>=end) elapsed = 0;
  const start = performance.now()-elapsed*1000;
  play.textContent = 'Pause';
  const frame = now => {
    elapsed = Math.min(end,(now-start)/1000);
    showSample(sampleAtTime(run.trace,elapsed));
    if (elapsed<end) animation = requestAnimationFrame(frame);
    else pause();
  };
  animation = requestAnimationFrame(frame);
});
scrub.addEventListener('input',()=>{
  if (!run) return;
  pause();
  const row = run.trace[Number(scrub.value)];
  elapsed = row.timeS;
  showSample(row);
});
download.addEventListener('click',()=>{
  if (!run || !sample) return;
  pause();
  const payload = {
    format:'aerolab-flight-run',schemaVersion:1,
    scenarioId:wind.value,sampleIndex:run.trace.indexOf(sample),
    conventions:{
      attitudeDeg:['bank','pitch','heading'],
      bodyAxes:['forward','right','down'],worldAxes:['runway forward','runway right','down'],
      forces:'Newton vectors. Lift, drag and side are flow-axis projections of the aerodynamic load; weight and wheel reaction use world axes.',
    },
    run,
  };
  const file = URL.createObjectURL(new Blob([JSON.stringify(payload)+'\n'],{type:'application/json'}));
  const link = document.createElement('a');
  link.href = file;
  link.download = `aerolab-trainer-${payload.scenarioId}.json`;
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(()=>URL.revokeObjectURL(file),1000);
});
wind.addEventListener('change',selectRun);
byId('camera').addEventListener('change',paint);
arrows.addEventListener('change',paint);
canvas.addEventListener('pointerdown',event=>{
  drag = [event.clientX,event.clientY];
  canvas.setPointerCapture(event.pointerId);
});
function orbit(x,y) {
  yaw += x;
  elevation = Math.max(.08,Math.min(1.2,elevation+y));
  paint();
}
canvas.addEventListener('pointermove',event=>{
  if (!drag) return;
  orbit((event.clientX-drag[0])*.006,(event.clientY-drag[1])*.006);
  drag = [event.clientX,event.clientY];
});
for (const event of ['pointerup','pointercancel','lostpointercapture']) canvas.addEventListener(event,()=>{drag=undefined;});
canvas.addEventListener('keydown',event=>{
  const direction = {ArrowLeft:[-.1,0],ArrowRight:[.1,0],ArrowUp:[0,.1],ArrowDown:[0,-.1]}[event.key];
  if (!direction) return;
  event.preventDefault();
  orbit(...direction);
});
new ResizeObserver(paint).observe(canvas);
selectRun();
if ('serviceWorker' in navigator) navigator.serviceWorker.register('./sw.js').catch(()=>{});
