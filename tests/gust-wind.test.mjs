import test from 'node:test';
import assert from 'node:assert/strict';
import {createGustWind,windDuringGust} from '../simulation/runtime/gust-wind.js';

const base = Object.freeze({windWorldMs:Object.freeze([0,.1,0]),densityKgM3:1.225});
const near = (actual,expected)=>assert.ok(Math.abs(actual-expected)<1e-13);

test('the gust returns to the same base wind before and after a smooth timed pulse', () => {
  const input = {startS:2,durationS:1,peakWorldMs:[-.2,.4,-.6]};
  const gust = createGustWind(input);
  for (const t of [0,1.999,2,3,3.001]) assert.equal(windDuringGust(base,gust,t),base);
  assert.deepEqual(windDuringGust(base,gust,2.5).windWorldMs,[-.2,.5,-.6]);
  for (const time of [2.25,2.75]) {
    const current = windDuringGust(base,gust,time);
    current.windWorldMs.forEach((v,i)=>near(v,[-.1,.3,-.3][i]));
    assert.equal(current.densityKgM3,base.densityKgM3);
  }
  const eps=1e-5;
  assert.ok(Math.abs(windDuringGust(base,gust,2+eps).windWorldMs[0]/eps)<3e-5);
  assert.ok(Math.abs(windDuringGust(base,gust,3-eps).windWorldMs[0]/eps)<3e-5);
  assert.deepEqual(base.windWorldMs,[0,.1,0]);
  input.peakWorldMs[0]=7;
  assert.deepEqual(gust.peakWorldMs,[-.2,.4,-.6]);
  assert.ok(Object.isFrozen(gust.peakWorldMs));
});

test('zero gust preserves the original environment exactly', () => {
  const gust = createGustWind({startS:0,durationS:.2,peakWorldMs:[0,0,0]});
  assert.equal(windDuringGust(base,gust,.1),base);
  assert.equal(windDuringGust(base,null,.1),base);
});

test('invalid gust inputs fail instead of producing a nonfinite wind vector', () => {
  const valid = {startS:1,durationS:2,peakWorldMs:[0,.1,0]};
  for (const value of [null,{}, {...valid,startS:-1}, {...valid,durationS:0},
    {...valid,durationS:Infinity}, {...valid,startS:1e100}, {...valid,peakWorldMs:[NaN,.1,0]},
    {...valid,peakWorldMs:[0,.1]}, {...valid,peakWorldMs:Array(3)}, {...valid,altitudeM:2}]) {
    assert.throws(()=>createGustWind(value));
  }
});
