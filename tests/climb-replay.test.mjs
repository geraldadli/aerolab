import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {sampleAtTime,pointInWorld,envelopeWireframe} from '../simulation/preview/replay-model.js';
const run=JSON.parse(readFileSync(new URL('../simulation/preview/climb-replay.json',import.meta.url)));
test('replay: uses exact recorded states, including endpoints and crossing sample',()=>{
  assert.ok(run.ok);assert.equal(sampleAtTime(run.trace,-10),run.trace[0]);assert.equal(sampleAtTime(run.trace,100),run.trace.at(-1));
  const row=run.trace[500];assert.equal(sampleAtTime(run.trace,row.timeS+.001),row);
  assert.ok(sampleAtTime(run.trace,run.clearanceEvent.timeBracketS[1]).clearance.cleared);
  assert.throws(()=>sampleAtTime([],0));assert.throws(()=>sampleAtTime(run.trace,NaN));
});
test('replay: body quaternion and translation drive true-scale physical coordinates',()=>{
  const s={positionWorldM:[10,2,-15],orientationBodyToWorld:[Math.SQRT1_2,0,0,Math.SQRT1_2]};
  const p=pointInWorld(s,[1,0,0]);p.forEach((v,i)=>assert.ok(Math.abs(v-[10,3,-15][i])<1e-12));
  const local={...s,positionWorldM:[0,0,0],orientationBodyToWorld:[1,0,0,0]};
  const lines=envelopeWireframe(run.envelope,local),wing=lines.filter(l=>l.part==='main-wing').flatMap(l=>[l.a,l.b]);
  assert.ok(Math.abs(Math.max(...wing.map(p=>p[1]))-Math.min(...wing.map(p=>p[1]))-1.84)<1e-12);
  const snapshot=JSON.stringify(run);envelopeWireframe(run.envelope,run.trace.at(-1).state);assert.equal(JSON.stringify(run),snapshot);
});
