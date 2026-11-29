import { compareAirfoils, airfoilCurve, cloudJSON } from './airfoil-data.js';
import { AIRFOIL_NAMES, DEFAULT_EXPERIMENT, FOCUS_TARGETS, AIRFOIL_COACH_SCHEMA, conditions, sectionLoads, validateDataset, makeGuidance, experimentChange, nearestMeasurement, coachPrompt, parseCoachAnswer } from './airfoil-experiments.js?v=3';
import { connectFirebase, isConnected, setCloudAllowed, askCoach, deviceAvailability, prepareLocal, isDevicePrepared } from './firebase-client.js?v=0.1.4';
import { FIREBASE_CONFIG, APP_CHECK_SITE_KEY } from './firebase-config.js';

const $=s=>document.querySelector(s), $$=s=>[...document.querySelectorAll(s)];
const COLORS={e387:'#82bcff',sd7037:'#ffb26c',clarky:'#83e9ac'};
let dataset=null, validation=null, measured=null, measurementPromise=null;
let state={...DEFAULT_EXPERIMENT}, results=[], level='beginner', baseline=null, guidance=null, revision=0, busy=false, aiFocus='comparison';
let device = 'checking', preparing = false, coachMessage = '';
const cloudConsent = $('#cloud-coach-consent');
const questionForm = $('#airfoil-question-form');
const questionField = $('#airfoil-question');
const askButton = $('#ask-airfoil-coach');
const fmt=(n,d=1)=>Number(n).toLocaleString('en-US',{maximumFractionDigits:d,minimumFractionDigits:d});
const reduced=matchMedia('(prefers-reduced-motion: reduce)').matches;
async function loadData() {
  $('#load-error').hidden=true; $('#dataset-status').textContent='Connecting to the cloud airfoil dataset…';
  try {
    const [data, evidence]=await Promise.all([cloudJSON('airfoils.json'),cloudJSON('validation.json')]);
    dataset=validateDataset(data); validation=evidence;
    $('#dataset-status').classList.add('ready');
    $('#dataset-status').textContent=`Kaggle results connected · 3 airfoils · 2,058 predictions · NeuralFoil ${dataset.model.versions.neuralfoil} · generated ${dataset.generated_at_utc.slice(0,10)}`;
    render();
  } catch(error) {
    dataset=null; results=[];
    $('#dataset-status').classList.remove('ready'); $('#dataset-status').textContent='Cloud dataset not connected';
    $('#load-error-text').textContent=`${error.message} No substitute airfoil numbers are shown.`; $('#load-error').hidden=false;
    $('#guidance-title').textContent='Connect the evidence first'; $('#guidance-body').textContent='Use Retry cloud connection when you are online. The data are not stored in a persistent browser cache.';
    $('#comparison-cards').replaceChildren(); $('#comparison-note').textContent='No predictions loaded.';
    $('#polar-chart').replaceChildren(); $('#apply-experiment').disabled=true; $('#ask-airfoil-coach').disabled=true;
  }
}
function change(patch) {
  state={...state,...patch}; revision++;
  $('#ai-answer').hidden=true;
  coachMessage = busy ? 'Conditions changed. Request a new explanation for these results.' : '';
  render();
}
for(const [key,id,min,max] of [['alphaDeg','alpha',-8,16],['speed','speed',1,80],['chord','chord',.05,1]]) {
  const range=$(`#af-${id}`), input=$(`#af-${id}-value`);
  range.addEventListener('input',()=>change({[key]:Number(range.value)}));
  const commitValue=()=>{ const value=Number(input.value); if(input.value!==''&&Number.isFinite(value)&&value>=min&&value<=max){if(value!==Number(state[key].toFixed(key==='speed'?4:2)))change({[key]:value});}else{ input.value=state[key];input.setCustomValidity(`Use a value between ${min} and ${max}.`);input.reportValidity();setTimeout(()=>input.setCustomValidity(''),1500); } };
  input.addEventListener('change',commitValue);
  input.addEventListener('blur',commitValue);
  input.addEventListener('keydown',event=>{if(event.key==='Enter'){event.preventDefault();commitValue();}});
}
$$('[data-foil]').forEach(b=>b.addEventListener('click',()=>change({airfoilId:b.dataset.foil})));
$$('[data-level]').forEach(b=>b.addEventListener('click',()=>{level=b.dataset.level;document.body.classList.toggle('technical',level==='technical');$$('[data-level]').forEach(x=>x.setAttribute('aria-pressed',String(x===b)));change({});}));
$('#retry-data').addEventListener('click',loadData);
$('#reset-airfoil').addEventListener('click',()=>{baseline=null;change({...DEFAULT_EXPERIMENT});});
$('#reference-condition').addEventListener('click',()=>change({...DEFAULT_EXPERIMENT,airfoilId:state.airfoilId}));
$('#pin-condition').addEventListener('click',()=>{if(!results.length)return;baseline={state:{...state},selected:{...results.find(r=>r.airfoilId===state.airfoilId)}};renderBaseline();});
$('#clear-condition').addEventListener('click',()=>{baseline=null;renderBaseline();});
$('#apply-experiment').addEventListener('click',()=>{if(!guidance)return;if(results.length)baseline={state:{...state},selected:{...results.find(r=>r.airfoilId===state.airfoilId)}};change(experimentChange(guidance.experiment.id,state));highlight(guidance.focus);});
$('#show-critical').addEventListener('click',()=>highlight(guidance?.focus||'flow'));
$('#ai-focus').addEventListener('click',()=>highlight(aiFocus));
$('#plot-metric').addEventListener('change',renderPlot);
$('#show-measurements').addEventListener('change',async()=>{
  if(!$('#show-measurements').checked){renderPlot();return;}
  $('#measurement-note').textContent='Loading wind-tunnel observations from the cloud…';
  try { measurementPromise ||= cloudJSON('experimental.json'); measured=await measurementPromise;renderPlot(); }
  catch(error){measurementPromise=null;$('#show-measurements').checked=false;$('#measurement-note').textContent='Measured observations are unavailable. The plotted model predictions are unchanged.';}
});
function highlight(key) {
  const target=document.getElementById(FOCUS_TARGETS[key]); if(!target)return;
  $$('.coach-highlight').forEach(el=>el.classList.remove('coach-highlight'));
  target.classList.add('coach-highlight');target.scrollIntoView({behavior:reduced?'auto':'smooth',block:'center'});target.focus({preventScroll:true});
  setTimeout(()=>target.classList.remove('coach-highlight'),6000);
}
function render() {
  for(const [key,id,min,max]of[['alphaDeg','alpha',-8,16],['speed','speed',1,80],['chord','chord',.05,1]]){
    $(`#af-${id}`).value=state[key];$(`#af-${id}-value`).value=Number(state[key].toFixed(key==='speed'?4:2));
    $(`#af-${id}`).style.setProperty('--range',`${100*(state[key]-min)/(max-min)}%`);
  }
  $$('[data-foil]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.foil===state.airfoilId)));
  const flow=conditions(state);$('#re-value').textContent=fmt(flow.reynolds,0);
  $('#flow-feedback').textContent=`Speed × chord sets this flow scale. Dataset range: 60,000–2,000,000.`;
  $('#scene-name').textContent=AIRFOIL_NAMES[state.airfoilId];$('#scene-angle').textContent=`${fmt(state.alphaDeg)}°`;
  $('#send-wing').href=`./?airfoil=${encodeURIComponent(state.airfoilId)}`;
  $('#send-wing').textContent=`Use ${AIRFOIL_NAMES[state.airfoilId]} in Wing Fundamentals →`;
  $('#angle-feedback').textContent=state.alphaDeg < -6 || state.alphaDeg > 10?'Outside the suggested demo range. Inspect the model limits.':'';
  if(!dataset){paintCoach();return;}
  try {results=compareAirfoils(dataset,{alphaDeg:state.alphaDeg,reynolds:flow.reynolds});$('#unsupported').hidden=true;}
  catch(error){results=[];$('#unsupported').hidden=false;$('#unsupported').textContent='This flow condition is outside the supplied data. Adjust speed or chord, or load the notebook reference. No extrapolated coefficients are shown.';}
  guidance=makeGuidance(state,results,level);$('#guidance').classList.toggle('attention',guidance.severity==='attention');
  $('#guidance-badge').textContent=guidance.severity==='attention'?'ATTENTION / RULE':'LIVE GUIDANCE / RULES';
  $('#guidance-title').textContent=guidance.title;$('#guidance-body').textContent=guidance.body;
  $('#next-title').textContent=guidance.experiment.title;$('#next-body').textContent=guidance.experiment.body;
  $('#apply-experiment').disabled=false;$('#pin-condition').disabled=!results.length;
  paintCoach();
  renderScene(flow);renderCards(flow);renderPlot();renderBaseline();renderEvidence();
}
function geometryPath(foil,scale=100,offsetX=0,offsetY=0) {
  return foil.coordinates.map(([x,y],i)=>`${i?'L':'M'}${(offsetX+x*scale).toFixed(3)},${(offsetY-y*scale).toFixed(3)}`).join(' ')+'Z';
}
function renderScene(flow) {
  const foil=dataset.airfoils.find(f=>f.id===state.airfoilId),selected=results.find(r=>r.airfoilId===state.airfoilId), svg=$('#airfoil-scene');
  let grid='';for(let x=0;x<=720;x+=40)grid+=`<path d="M${x},0V270"/>`;for(let y=0;y<=270;y+=40)grid+=`<path d="M0,${y}H720"/>`;
  const liftEnd=selected?.cl<0?230:48,loads=selected?sectionLoads(selected,flow):null;
  svg.innerHTML=`<defs><marker id="force-lift" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0,0L10,5L0,10Z" fill="#82bcff"/></marker><marker id="force-drag" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0L10,5L0,10Z" fill="#ffb26c"/></marker></defs><g stroke="#83b4a1" stroke-opacity=".2" fill="none">${grid}</g><path d="M35,137H150" stroke="#83b4a1" stroke-width="2" marker-end="url(#force-lift)"/><text x="35" y="120" fill="#abc2b7" font-size="13">Air ${fmt(state.speed,2)} m/s</text><g transform="rotate(${state.alphaDeg},270,145)"><path d="M190,145H550" stroke="#a0bbab" stroke-dasharray="4 5"/><path d="${geometryPath(foil,320,190,145)}" fill="#dbe7ce" stroke="#f2f6e8" stroke-width="1.5"/><circle cx="270" cy="145" r="4" fill="#ffb26c"/></g>${loads?`<path d="M270,134V${liftEnd}" stroke="#82bcff" stroke-width="2.5" marker-end="url(#force-lift)"/><text x="282" y="${liftEnd+3}" fill="#9fceff" font-size="13">Lift ${fmt(loads.liftPerSpan,2)} N/m</text><path d="M495,176H600" stroke="#ffb26c" stroke-width="2.5" marker-end="url(#force-drag)"/><text x="480" y="202" fill="#ffc99f" font-size="13">Drag ${fmt(loads.dragPerSpan,3)} N/m</text><text x="35" y="249" fill="#abc2b7" font-size="12">Quarter-chord moment: ${fmt(loads.momentPerSpan,3)} N·m/m (${selected.cm<0?'nose-down':'nose-up'})</text>`:'<text x="220" y="230" fill="#edc89e" font-size="13">Geometry only · no supported prediction at this condition</text>'}`;
  svg.setAttribute('aria-label',`${foil.name} nominal section at ${state.alphaDeg} degrees. ${loads?`Lift ${fmt(loads.liftPerSpan,2)} newtons per metre, profile drag ${fmt(loads.dragPerSpan,3)} newtons per metre. Arrows indicate direction only.`:'Unsupported condition; no forces shown.'}`);
}
function renderCards(flow) {
  const wrap=$('#comparison-cards');wrap.replaceChildren();
  for(const r of results){
    const foil=dataset.airfoils.find(f=>f.id===r.airfoilId),load=sectionLoads(r,flow),card=document.createElement('article');
    card.className='foil-card'+(r.airfoilId===state.airfoilId?' selected':'');
    // Only fixed labels, allowlisted names and validated numeric data enter this markup.
    card.innerHTML=`<button aria-label="Inspect ${AIRFOIL_NAMES[r.airfoilId]}" aria-pressed="${r.airfoilId===state.airfoilId}">${AIRFOIL_NAMES[r.airfoilId]}</button><svg viewBox="0 0 110 25" aria-hidden="true"><path d="${geometryPath(foil,100,5,20)}" fill="${COLORS[r.airfoilId]}" opacity=".7"/></svg><dl><div><dt>Lift / metre</dt><dd>${fmt(load.liftPerSpan,2)} N/m</dd></div><div><dt>Drag / metre</dt><dd>${fmt(load.dragPerSpan,3)} N/m</dd></div><div class="efficiency"><dt>Section L/D</dt><dd>${fmt(r.liftToDrag)}</dd></div><div class="technical-only"><dt>cl</dt><dd>${fmt(r.cl,4)}</dd></div><div class="technical-only"><dt>cd</dt><dd>${fmt(r.cd,5)}</dd></div><div class="technical-only"><dt>cm</dt><dd>${fmt(r.cm,4)}</dd></div><div class="technical-only"><dt>Diagnostic</dt><dd>${fmt(r.analysisConfidence,3)}</dd></div></dl>`;
    card.querySelector('button').addEventListener('click',()=>change({airfoilId:r.airfoilId}));wrap.append(card);
  }
  $('#comparison-note').textContent=results.length?`Same angle, speed and chord for every shape. ${results[0].interpolated?'Coefficients interpolated in angle and log(Re).':'Exact grid conditions.'} Section lift/drag excludes finite-wing induced drag.`:'Adjust the flow condition to compare supported predictions.';
}
function renderPlot() {
  const svg=$('#polar-chart');svg.replaceChildren();if(!dataset||!results.length)return;
  const metric=$('#plot-metric').value,re=conditions(state).reynolds;
  const series=dataset.airfoils.map(f=>({id:f.id,rows:airfoilCurve(dataset,f.id,re)}));
  const overlay=$('#show-measurements').checked?nearestMeasurement(measured,state.airfoilId,metric,re):null;
  const vals=series.flatMap(s=>s.rows.map(r=>r[metric]));
  const points=overlay?.observations.filter(p=>p.alpha_deg>=-8&&p.alpha_deg<=16&&Number.isFinite(p[metric]))||[];
  vals.push(...points.map(p=>p[metric]));
  const min=Math.min(0,...vals),max=Math.max(...vals),padding=Math.max((max-min)*.08,.01),lo=min-padding,hi=max+padding;
  const x=a=>48+(a+8)/24*580,y=v=>18+(hi-v)/(hi-lo)*201;
  let html=`<rect x="${x(-8)}" y="18" width="${x(-6)-x(-8)}" height="201" fill="#302619"/><rect x="${x(10)}" y="18" width="${x(16)-x(10)}" height="201" fill="#302619"/>`;
  for(let i=0;i<5;i++){const v=lo+(hi-lo)*i/4;html+=`<path d="M48,${y(v)}H628" stroke="#34473e"/><text x="40" y="${y(v)+4}" text-anchor="end" font-size="10" fill="#a2b6a8">${v.toFixed(metric==='cd'?3:2)}</text>`;}
  for(const a of[-8,-4,0,4,8,12,16])html+=`<text x="${x(a)}" y="239" text-anchor="middle" font-size="11" fill="#a2b6a8">${a}°</text>`;
  for(const s of series){html+=`<path d="${s.rows.map((r,i)=>`${i?'L':'M'}${x(r.alphaDeg).toFixed(2)},${y(r[metric]).toFixed(2)}`).join(' ')}" stroke="${COLORS[s.id]}" stroke-width="${s.id===state.airfoilId?2.8:1.7}" fill="none"/>`;const r=results.find(p=>p.airfoilId===s.id);html+=`<circle cx="${x(state.alphaDeg)}" cy="${y(r[metric])}" r="4" fill="${COLORS[s.id]}" stroke="white" stroke-width="1.4"/>`;}
  html+=`<path d="M${x(state.alphaDeg)},18V219" stroke="#7e9184" stroke-dasharray="3 5" opacity=".4"/><text x="338" y="257" font-size="10" fill="#a2b6a8" text-anchor="middle">Angle of attack · degrees</text>`;
  points.forEach(p=>{html+=`<circle cx="${x(p.alpha_deg)}" cy="${y(p[metric])}" r="3" fill="white" stroke="#0b1315" stroke-width="1.5"/>`;});
  svg.innerHTML=html;svg.setAttribute('aria-label',`${metric} versus angle for three airfoils at Reynolds number ${Math.round(re)}. ${points.length} measured points displayed.`);
  $('#measurement-note').textContent=!$('#show-measurements').checked?'Measurements stay separate from predictions.':metric==='liftToDrag'?'Measured lift and drag were taken in separate runs; no combined measured lift/drag ratio is invented.':!measured?'Loading measured observations…':overlay?`Hollow dots: ${AIRFOIL_NAMES[state.airfoilId]}, measured ${overlay.kind} run at Re ${fmt(overlay.reynolds_average,0)}; current prediction Re ${fmt(re,0)}. ${overlay.kind==='lift'?'Increasing-angle branch.':''} Nearby conditions, not an exact match.`:'No clean measured run is within 25% of this Reynolds number. Try a different flow condition.';
}
function renderBaseline() {
  $('#clear-condition').hidden=!baseline;$('#pin-condition').textContent=baseline?'Replace pinned condition':'Pin condition';
  if(!baseline){$('#baseline-note').textContent='Pin these conditions, then change one input to compare. This comparison stays in memory for this visit.';return;}
  if(!results.length){$('#baseline-note').textContent='Pinned condition retained. Return to supported conditions to calculate the difference.';return;}
  const changed=Object.keys(DEFAULT_EXPERIMENT).filter(k=>Math.abs(state[k]-baseline.state[k])>1e-8||(typeof state[k]==='string'&&state[k]!==baseline.state[k]));
  const names={airfoilId:'shape',alphaDeg:'angle',speed:'speed',chord:'chord'};
  const r=results.find(p=>p.airfoilId===state.airfoilId),difference=r.liftToDrag-baseline.selected.liftToDrag;
  $('#baseline-note').textContent=`Changed: ${changed.length?changed.map(k=>names[k]).join(', '):'nothing yet'}. Section lift/drag ${difference>=0?'+':''}${fmt(difference)} from the pinned condition. ${changed.length>1?'Several inputs changed, so the difference cannot be attributed to only one.':changed.length===1?'One independent input changed: a controlled comparison.':''}`;
}
function renderEvidence() {
  const m=validation?.aggregate?.[state.airfoilId];
  $('#evidence-summary').textContent=`${AIRFOIL_NAMES[state.airfoilId]}: descriptive comparison against clean UIUC wind-tunnel runs. All three airfoils together retain 883 observations in 30 runs. These averages cover several measured conditions; they are not an uncertainty estimate for your selected point.`;
  if(!m){$('#evidence-values').textContent='Comparison metrics unavailable.';return;}
  $('#evidence-values').innerHTML=`<div class="evidence-stats"><span>Lift coefficient MAE · ${Number(m.lift_cl.n)} points<strong>${fmt(m.lift_cl.mae,5)}</strong></span><span>Drag coefficient MAE · ${Number(m.drag_cd.n)} points<strong>${fmt(m.drag_cd.mae,5)}</strong></span><span>Moment coefficient MAE · ${Number(m.lift_cm.n)} points<strong>${fmt(m.lift_cm.mae,5)}</strong></span></div>`;
}
function paintCoach() {
  const prepared = isDevicePrepared();
  const availability = prepared ? 'On-device ready' : device === 'checking' ? 'Checking on-device AI…'
    : device === 'available' ? 'On-device AI available' : device === 'unavailable' ? 'Device model unavailable' : 'On-device setup available';
  $('#ai-status').textContent = coachMessage || (cloudConsent.checked
    ? `${availability} · Cloud fallback allowed.`
    : device === 'unavailable' ? 'Local AI is unavailable here. Allow cloud fallback to get an AI explanation.' : availability);
  $('#airfoil-ai-mode').textContent = cloudConsent.checked ? 'Local AI + cloud fallback' : 'On-device only';
  const canAsk = prepared || device === 'available' || cloudConsent.checked;
  askButton.disabled = busy || preparing || !results.length || !canAsk;
  askButton.textContent = questionField.value.trim() ? 'Ask AI ✳' : 'Explain this experiment with AI ✳';
  $('#prepare-airfoil-coach').hidden = device === 'unavailable' || prepared;
  $('#prepare-airfoil-coach').disabled = busy || preparing || device === 'checking';
}

function setCoachStatus(message) {
  coachMessage = message;
  paintCoach();
}

async function connectAirfoilCoach() {
  if (isConnected()) return;
  await connectFirebase(FIREBASE_CONFIG, { siteKey: APP_CHECK_SITE_KEY, responseSchema: AIRFOIL_COACH_SCHEMA });
}

cloudConsent.addEventListener('change', () => {
  setCloudAllowed(cloudConsent.checked);
  revision++;
  $('#ai-answer').hidden = true;
  setCoachStatus(busy ? 'AI settings changed. Request a new explanation when ready.' : '');
});
$('#prepare-airfoil-coach').addEventListener('click', async () => {
  if (preparing || busy) return;
  preparing = true;
  setCoachStatus('Connecting to Firebase…');
  try {
    await connectAirfoilCoach();
    if (device !== 'available' && navigator.userActivation && !navigator.userActivation.isActive) {
      setCoachStatus('Select Prepare on-device again to start the Chrome download.');
      return;
    }
    setCoachStatus('Preparing the on-device model…');
    await prepareLocal(progress => setCoachStatus(`Downloading the on-device model · ${Math.round(progress * 100)}%`));
    device = 'available';
    setCoachStatus('On-device model ready. Choose Explain this experiment with AI.');
  } catch (error) {
    setCoachStatus(String(error.message).slice(0, 220));
  } finally {
    preparing = false;
    paintCoach();
  }
});
questionField.addEventListener('input', () => {
  revision++;
  $('#ai-answer').hidden = true;
  setCoachStatus(busy ? 'Question changed. Ask again when ready.' : '');
});
questionField.addEventListener('keydown', event => {
  if (event.key !== 'Enter' || event.shiftKey || event.isComposing) return;
  event.preventDefault();
  if (!askButton.disabled) questionForm.requestSubmit(askButton);
});
questionForm.addEventListener('submit', async event => {
  event.preventDefault();
  if (askButton.disabled) return;
  const captured = revision;
  const current = () => captured === revision;
  const prompt = coachPrompt(state, results, guidance, level, validation?.aggregate?.[state.airfoilId], questionField.value);
  const fallback = guidance.focus;
  busy = true;
  $('#ai-answer').hidden = true;
  setCoachStatus('Connecting to Firebase…');
  try {
    await connectAirfoilCoach();
    if (!current()) return;
    if (device === 'available' && !isDevicePrepared()) {
      setCoachStatus('Starting on-device AI…');
      try { await prepareLocal(); } catch (error) { if (!cloudConsent.checked) throw error; }
    }
    if (!current()) return;
    const response = await askCoach(prompt, { onStatus: message => { if (current()) setCoachStatus(message); } });
    if (!current()) return;
    const answer = parseCoachAnswer(response.text, fallback);
    aiFocus = answer.focus;
    $('#ai-summary').textContent = answer.summary;
    $('#ai-reason').textContent = answer.reason;
    $('#ai-source').textContent = response.source === 'IN_CLOUD' ? 'Cloud AI'
      : response.source === 'ON_DEVICE' ? 'On-device AI' : 'AI · source unreported';
    $('#ai-answer').hidden = false;
    setCoachStatus(`${level === 'technical' ? 'Technical' : 'Plain-language'} explanation · ${(response.duration / 1000).toFixed(1)} s`);
  } catch (error) {
    if (current()) setCoachStatus(`AI could not finish. Live guidance is available. ${String(error.message).slice(0, 220)}`);
  } finally {
    busy = false;
    paintCoach();
  }
});
cloudConsent.checked = false;
setCloudAllowed(false);
deviceAvailability().then(available => { device = available; paintCoach(); });
window.addEventListener('offline',()=>{$('#dataset-status').textContent='Offline · only this visit’s in-memory results remain available; cloud AI and new data requests need internet.';});
window.addEventListener('online',()=>{if(!dataset)loadData();else $('#dataset-status').textContent='Cloud connection restored · Kaggle results available in this visit.';});
loadData();
