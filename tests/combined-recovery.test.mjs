import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {COMBINED_CASES,requireMatchedCombinedReference,assessCombinedRecovery,compareCombinedRefinement} from '../scripts/combined-recovery.mjs';
import {createClimbDisturbance} from '../simulation/runtime/climb-disturbance.js';
import {quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
const saved=JSON.parse(readFileSync(new URL('../docs/flight-climb-verification.json',import.meta.url))).runs[0];
// Synthetic traces isolate protocol/acceptance logic; they are not flight evidence.
function fixture(disturbed=false){
  const last=saved.trace.at(-1),wind=.1,entry=3.22;
  const trace=Array.from({length:1501},(_,i)=>{
    const timeS=i*.01,error=disturbed&&timeS>=6.5?(timeS<7?1:Math.exp(-2*(timeS-7))):0;
    return {...last,timeS,phase:timeS>entry?'climb':'setup',state:{...last.state,timeS,positionWorldM:[80+15*timeS,0,-20],velocityWorldMs:[15,0,-1],orientationBodyToWorld:quaternionFromEuler(error*Math.PI/180,0,0),angularVelocityBodyRadS:[0,0,0]},
      bankDeg:error,headingDeg:0,pitchDeg:0,gammaDeg:6,airspeedMs:15,energyWh:0,guidanceIntegrals:{path:0,speed:0},
      command:{...last.command,pathGuidance:{...last.command.pathGuidance,biasDeg:0,bankTargetDeg:0,limited:false}},
      windCompensation:{biasRad:0,biasDeg:0,held:false,actuatorBlocked:false},actuatorStatus:{saturated:{},rateLimited:{}}};
  });
  const run={...saved,ok:true,fullyCalibrated:true,trace,state:trace.at(-1).state,observationEndS:15,
    baseline:{...saved.baseline,state:{...saved.baseline.state,timeS:entry}},climbEnvironment:{densityKgM3:1.225,dynamicViscosityPaS:1.789e-5,windWorldMs:[0,wind,0]},crosswindExperiment:{crosswindMs:wind,entryTimeS:entry}};
  if(disturbed)run.disturbance=createClimbDisturbance({inertiaBodyKgM2:saved.baseline.modelSources.inertiaBodyKgM2},{axis:'roll',sign:1});
  return run;
}
test('combined protocol: twelve unique cases cover both wind signs and every signed axis',()=>{
  assert.equal(COMBINED_CASES.length,12);assert.equal(new Set(COMBINED_CASES.map(c=>c.id)).size,12);
  for(const w of [-.1,.1])for(const axis of ['roll','pitch','yaw'])for(const sign of [-1,1])assert.equal(COMBINED_CASES.filter(c=>c.climbCrosswindMs===w&&c.disturbance.axis===axis&&c.disturbance.sign===sign).length,1);
  assert.ok(Object.isFrozen(COMBINED_CASES[0].disturbance));
});
test('combined reference: wrong wind, integration, controller, pulse or window rejects',()=>{
  const reference=fixture(),run=fixture(true);requireMatchedCombinedReference(reference,run);
  for(const mutate of [r=>r.crosswindExperiment.crosswindMs=-.1,r=>r.climbEnvironment.windWorldMs[1]=0,r=>r.integration.airStepS=.00125,r=>r.controller.targetSpeedMs=16,r=>r.modelVersion='different',r=>r.observationEndS=14,r=>r.disturbance={...run.disturbance}]){
    const r=structuredClone(reference);mutate(r);assert.throws(()=>requireMatchedCombinedReference(r,run));
  }
  for(const mutate of [r=>r.disturbance.startS=6.4,r=>r.disturbance.peakAngularAccelerationRadS2=.25,r=>r.disturbance.peakMomentBodyNm[0]*=.5]){
    const r=structuredClone(run);mutate(r);assert.throws(()=>requireMatchedCombinedReference(reference,r));
  }
});
test('combined acceptance: valid recovery passes and pre-pulse physical or trim changes fail',()=>{
  const reference=fixture(),run=fixture(true);const a=assessCombinedRecovery(reference,run);assert.ok(a.accepted,a.reasons.join(';'));
  for(const mutate of [r=>r.trace[400].state.positionWorldM[1]=.001,r=>r.trace[400].windCompensation.biasDeg=.001]){
    const r=structuredClone(run);mutate(r);const b=assessCombinedRecovery(reference,r);assert.equal(b.prefixUnchanged,false);assert.equal(b.accepted,false);
  }
});
test('combined acceptance: matched relative attitude cannot hide an absolute path offset',()=>{
  const reference=fixture(),run=fixture(true);for(const r of [reference,run])for(const t of r.trace)t.state.positionWorldM[1]=.2;
  const a=assessCombinedRecovery(reference,run);assert.ok(a.assessment.recovered);assert.equal(a.pathAssessment.accepted,false);assert.equal(a.referenceAccepted,false);assert.equal(a.accepted,false);
});
test('combined acceptance: truncated, missing samples and control saturation cannot pass',()=>{
  const reference=fixture(),run=fixture(true);
  for(const mutate of [r=>{r.trace=r.trace.slice(0,-20);r.state=r.trace.at(-1).state;},r=>r.trace.splice(900,1),r=>r.trace[900].actuatorStatus.saturated={aileronDeg:true}]){
    const r=structuredClone(run);mutate(r);assert.equal(assessCombinedRecovery(reference,r).accepted,false);
  }
});
test('combined refinement: preserve gates and distinguish never settled from recovered',()=>{
  const c={id:'fixture',run:{ok:true,integration:{airStepS:.0025},state:{positionWorldM:[0,0,0],angularVelocityBodyRadS:[0,0,0]}},result:{accepted:true,assessment:{accepted:true,peakAttitudeErrorDeg:1,settleTimeS:2},pathAssessment:{accepted:true,settleTimeS:3}}};
  assert.ok(compareCombinedRefinement(c,c).passes);
  const bad=structuredClone(c);bad.run.state.positionWorldM[1]=.021;assert.equal(compareCombinedRefinement(c,bad).passes,false);
  bad.run.state.positionWorldM[1]=0;bad.result.pathAssessment.settleTimeS=null;assert.equal(compareCombinedRefinement(c,bad).passes,false);
  bad.result.assessment.settleTimeS=null;assert.equal(compareCombinedRefinement(bad,bad).settleTimeS,0);
  bad.result.accepted=false;assert.equal(compareCombinedRefinement(c,bad).classificationAgrees,false);
});
