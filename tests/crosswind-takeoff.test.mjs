import test from 'node:test';
import assert from 'node:assert/strict';
import {calibrated} from './helpers/calibration-cases.mjs';
import {CALM_ENVIRONMENT,createCalmTakeoff,runCalmTakeoff} from '../simulation/runtime/calm-takeoff.js';
import {createCalmClimb,runCalmClimb} from '../simulation/runtime/calm-climb.js';
import {airRelativeVelocityBody} from '../simulation/runtime/rigid-body.js';

const model = createCalmTakeoff(calibrated);

test('takeoff crosswind is bounded and incompatible with a different airborne experiment', () => {
  for (const takeoffCrosswindMs of [-.1001,.1001,Infinity,NaN,null,'0.1']) {
    assert.throws(() => runCalmTakeoff(model,{takeoffCrosswindMs}), /Takeoff crosswind/);
  }
  const climb = createCalmClimb(calibrated);
  for (const extra of [{climbCrosswindMs:.1},{observationEndS:14},{stopAfter:'climb'},
    {disturbance:{axis:'roll',sign:1}}]) {
    assert.throws(() => runCalmClimb(climb,{takeoffCrosswindMs:.1,...extra}), /same wind throughout/);
  }
  assert.equal(model.environment,CALM_ENVIRONMENT);
});

test('ground roll: crosswind changes airflow from rest without carrying the runway with it', () => {
  const runs = [-.1,.1].map(takeoffCrosswindMs => runCalmTakeoff(model,{takeoffCrosswindMs,stopAfter:'acceleration'}));
  for (const [i,run] of runs.entries()) {
    assert.ok(run.ok,run.reason);
    const wind = i===0 ? -.1 : .1;
    const atRest = run.trace[0];
    assert.deepEqual(run.environment.windWorldMs,[0,wind,0]);
    assert.deepEqual(atRest.state.velocityWorldMs,[0,0,0]);
    assert.ok(Math.abs(atRest.airspeedMs-Math.abs(wind))<1e-12);
    assert.equal(atRest.air.calibrationWeight,0);
    assert.ok(atRest.contacts.every(wheel => wheel.lateralVelocityMs===0));
    assert.equal(run.rotation,null);
    assert.equal(run.liftoff,null);
    assert.ok(run.trace.every(row => row.contacts.every(wheel => wheel.normalN>0)));

    for (const row of run.trace) {
      const airspeed = Math.hypot(...airRelativeVelocityBody(row.state,run.environment.windWorldMs));
      assert.equal(row.airspeedMs,airspeed);
      assert.ok(row.contacts.every(wheel => wheel.frictionPowerW<=1e-10));
    }
    assert.ok(run.trace.some(row => row.contacts.some(wheel => Math.abs(wheel.forceWorldN[1])>1e-5)));
  }
  assert.notEqual(runs[0].state.positionWorldM[1],runs[1].state.positionWorldM[1]);
});

test('windy takeoff without power reports failure and never invents a handoff to climb', () => {
  const run = runCalmClimb(createCalmClimb(calibrated,{powerLimitW:0}),{takeoffCrosswindMs:.1,maxTimeS:15});
  assert.equal(run.ok,false);
  assert.match(run.reason,/Time limit before requested takeoff checkpoint/);
  assert.equal(run.baseline.liftoff,null);
  assert.ok(run.trace.every(row => row.phase==='accelerate'&&row.propulsion.thrustN===0));
  assert.equal(run.state,run.trace.at(-1).state);
});
