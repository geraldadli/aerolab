import test from 'node:test';
import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {readFileSync} from 'node:fs';
import {sampleAtTime} from '../dist/trainer-view/preview/replay-model.js';
import {calibrated} from './helpers/calibration-cases.mjs';
import {calibratedAirLoads} from '../simulation/runtime/calibrated-air.js';
import {wheelContactLoads} from '../simulation/runtime/wheel-contact.js';
import {airRelativeVelocityBody,bodyToWorld,eulerFromQuaternion} from '../simulation/runtime/rigid-body.js';

const dot = (a,b) => a.reduce((sum,value,i)=>sum+value*b[i],0);
const nearVector = (a,b) => a.forEach((value,i)=>assert.ok(Math.abs(value-b[i])<1e-10,`vector component ${i}: ${value} versus ${b[i]}`));

const read = path => readFileSync(new URL('../'+path,import.meta.url));
const hash = bytes => createHash('sha256').update(bytes).digest('hex');
const calm = JSON.parse(read('docs/flight-climb-verification.json')).runs[0];
const calmSite = read('docs/flight-site-verification.json');
const crosswind = read('docs/flight-crosswind-takeoff-verification.json');
const windy = JSON.parse(crosswind).cases;

for (const [name,wind,source,report] of [
  ['calm',0,calm,calmSite],
  ['from-left',.1,windy.find(entry=>entry.wind===.1).run,crosswind],
  ['from-right',-.1,windy.find(entry=>entry.wind===-.1).run,crosswind],
]) {
  test(`main flight replay preserves verified ${name} states and departure events`,()=>{
    const replay = JSON.parse(read(`dist/trainer-view/${name}.json`));
    assert.equal(replay.sourceSha256,hash(report));
    assert.equal(replay.windMs,wind);
    assert.equal(replay.trace.length,source.trace.length);
    assert.deepEqual(replay.simulation.environment,source.baseline.environment);
    assert.deepEqual(replay.simulation.initialState,source.trace[0].state);
    assert.deepEqual(replay.simulation.integration,source.integration);
    assert.equal(replay.simulation.options.takeoffCrosswindMs,wind);
    for (const [i,row] of replay.trace.entries()) {
      const recorded = source.trace[i], environment = source.baseline.environment;
      assert.equal(row.timeS,recorded.timeS);
      assert.deepEqual(row.state,recorded.state);
      assert.deepEqual(row.actuators,recorded.actuators);
      assert.equal(row.energyWh,recorded.energyWh);
      assert.equal(row.airspeedMs,recorded.airspeedMs);
      assert.equal(row.clearance.minimumHeightM,recorded.clearance.minimumHeightM);
      const {orientationBodyToWorld:q} = row.state;
      nearVector(row.attitudeDeg,eulerFromQuaternion(q).map(angle=>angle*180/Math.PI));
      nearVector(row.attitudeDeg,[recorded.bankDeg,recorded.pitchDeg,recorded.headingDeg]);
      const air = calibratedAirLoads(calibrated.air,recorded.state,environment,recorded.actuators);
      const wheels = wheelContactLoads(calibrated.gearProfile.gear,recorded.state);
      const {lift,drag,side,thrust,weight,wheels:reaction} = row.forcesWorldN;
      nearVector(row.solverLoads.aeroBodyN,air.forceBodyN);
      nearVector(row.solverLoads.thrustBodyN,recorded.propulsion.forceBodyN);
      nearVector(row.solverLoads.wheelsWorldN,wheels.forceWorldN);
      nearVector(row.solverLoads.weightWorldN,[0,0,calibrated.body.massKg*calibrated.gravityMs2]);
      nearVector(lift.map((value,k)=>value+drag[k]+side[k]),bodyToWorld(q,air.forceBodyN));
      const airflow = bodyToWorld(q,airRelativeVelocityBody(recorded.state,environment.windWorldMs));
      assert.ok(Math.abs(dot(lift,airflow))<1e-10 && Math.abs(dot(side,airflow))<1e-10 && dot(drag,airflow)<=1e-10);
      nearVector(thrust,bodyToWorld(q,recorded.propulsion.forceBodyN));
      nearVector(reaction,wheels.forceWorldN);
      nearVector(weight,[0,0,calibrated.body.massKg*calibrated.gravityMs2]);
    }
    assert.deepEqual(replay.envelope,source.envelope);
    const site = wind===0 ? JSON.parse(calmSite).runs[0].assessment : windy.find(entry=>entry.wind===wind).assessment.site;
    assert.deepEqual(replay.site,site.site);
    assert.equal(replay.liftoffS,source.baseline.liftoff.timeBracketS[1]);
    assert.equal(replay.obstaclePassedS,site.passages[0].timeBracketS[1]);
    assert.equal(sampleAtTime(replay.trace,replay.liftoffS).phase,'liftoff');
    assert.equal(sampleAtTime(replay.trace,source.baseline.state.timeS).phase,'climb');
  });
}
