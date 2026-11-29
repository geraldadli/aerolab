import test from 'node:test';
import assert from 'node:assert/strict';
import { DEFAULT_EXPERIMENT, conditions, sectionLoads, makeGuidance, experimentChange, nearestMeasurement, parseCoachAnswer, coachPrompt } from '../dist/airfoil-experiments.js';

// Synthetic UI fixtures, not aerodynamic results or a replacement dataset.
const fixtures=[{airfoilId:'e387',cl:.7,cd:.01,cm:-.05,liftToDrag:70,analysisConfidence:.98},
 {airfoilId:'sd7037',cl:.8,cd:.01,cm:-.07,liftToDrag:80,analysisConfidence:.97},
 {airfoilId:'clarky',cl:.6,cd:.01,cm:-.04,liftToDrag:60,analysisConfidence:.99}];
test('reference conditions and section load units are internally consistent',()=>{
 const flow=conditions(DEFAULT_EXPERIMENT);assert.ok(Math.abs(flow.reynolds-200000)<1e-8);
 const loads=sectionLoads(fixtures[0],flow);assert.equal(loads.liftPerSpan,flow.dynamicPressure*.2*.7);
 assert.equal(loads.momentPerSpan,flow.dynamicPressure*.2**2*-.05);
});
test('unsupported and high-angle conditions take priority over a performance ranking',()=>{
 assert.equal(makeGuidance(DEFAULT_EXPERIMENT,[]).focus,'flow');
 const g=makeGuidance({...DEFAULT_EXPERIMENT,alphaDeg:14},fixtures);assert.equal(g.focus,'angle');assert.equal(g.severity,'attention');
 assert.match(g.body,/not a verified stall/);
});
test('low diagnostics are a warning, not a probability, and downward lift is explained',()=>{
 assert.equal(makeGuidance(DEFAULT_EXPERIMENT,fixtures.map(r=>({...r,analysisConfidence:.5}))).focus,'evidence');
 assert.match(makeGuidance(DEFAULT_EXPERIMENT,fixtures.map(r=>({...r,cl:-.2}))).title,/downward/);
});
test('suggested experiments change one independent input',()=>{
 for(const id of ['reference-speed','return-angle','increase-angle','decrease-angle','change-shape'])assert.equal(Object.keys(experimentChange(id,DEFAULT_EXPERIMENT)).length,1);
 assert.throws(()=>experimentChange('execute-arbitrary-code',DEFAULT_EXPERIMENT));
});
test('measurement overlay preserves separate runs and excludes the down sweep',()=>{
 const evidence={runs:[{airfoil_id:'e387',kind:'lift',reynolds_average:190000,observations:[{alpha_deg:4,cl:.8,sweep_branch:'up'},{alpha_deg:4,cl:.9,sweep_branch:'down'}]}]};
 assert.equal(nearestMeasurement(evidence,'e387','cl',200000).observations.length,1);
 assert.equal(nearestMeasurement(evidence,'e387','cl',1000000),null);
 assert.equal(nearestMeasurement(evidence,'e387','liftToDrag',200000),null);
 assert.equal(nearestMeasurement(evidence,'e387','cd',200000),null);
});
test('AI output cannot invent GUI actions or choose arbitrary selectors',()=>{
 const answer=parseCoachAnswer('{"summary":"Check the angle","focus":"body","reason":"One change"}','angle');
 assert.equal(answer.focus,'angle');assert.equal(answer.summary,'Check the angle');
 assert.equal(parseCoachAnswer('{"summary":"Review the result","focus":"constructor"}','evidence').focus,'evidence');
 assert.equal(parseCoachAnswer('A plain response','flow').focus,'flow');
 assert.equal(parseCoachAnswer('```json\n{"summary":"Look at moment","focus":"moment"}\n```','flow').focus,'moment');
 const prompt=coachPrompt(DEFAULT_EXPERIMENT,fixtures,makeGuidance(DEFAULT_EXPERIMENT,fixtures),'beginner',{});
 assert.match(prompt,/non-technical learner/);assert.match(prompt,/Do not invent pressure fields/);assert.match(prompt,/XFOIL/);
});

test('AI answers a typed question with the current experiment and keeps the blank-question shortcut', () => {
 const state = { ...DEFAULT_EXPERIMENT, airfoilId: 'clarky', alphaDeg: 6 };
 const args = [state, fixtures, makeGuidance(state, fixtures), 'beginner', {}];
 const prompt = coachPrompt(...args, '  Why does "chord" matter?  ');
 const context = JSON.parse(prompt.split('\n').at(-1));
 assert.match(prompt, /Answer the learnerQuestion field directly/);
 assert.equal(context.learnerQuestion, 'Why does "chord" matter?');
 assert.equal(context.state.airfoilId, 'clarky');
 assert.equal(context.flow.alphaDeg, 6);
 assert.equal(context.results[0].dragPerSpan, sectionLoads(fixtures[0], conditions(state)).dragPerSpan);
 assert.match(context.pitchingMomentReference, /quarter-chord/);
 assert.equal(coachPrompt(...args, '   '), coachPrompt(...args));
});
