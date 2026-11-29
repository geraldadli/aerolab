import test from 'node:test';
import assert from 'node:assert/strict';
import {sampleFlight} from '../dist/flight-3d.js';
test('3D replay samples both runs at the same elapsed time, including unequal sample intervals',()=>{
 const a=[{timeS:0,distanceM:0,pitchDeg:0},{timeS:2,distanceM:10,pitchDeg:6}];
 const b=[{timeS:0,distanceM:0,pitchDeg:0},{timeS:4,distanceM:12,pitchDeg:8}];
 assert.equal(sampleFlight(a,1).distanceM,5);assert.equal(sampleFlight(b,1).distanceM,3);
 assert.equal(sampleFlight(a,1).pitchDeg,3);assert.equal(sampleFlight(a,5).distanceM,10);
 assert.equal(sampleFlight([],2),null);assert.equal(sampleFlight(a,-1).distanceM,0);
});
