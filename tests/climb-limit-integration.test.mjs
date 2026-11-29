import assert from 'node:assert/strict';
import test from 'node:test';
import {climbSubstepEnds,integrateClimbPathAtLimit} from '../simulation/climb-limit-integration.mjs';

const integrate = (increment, demand, gamma = 6, integral = 0) =>
  integrateClimbPathAtLimit(integral, increment, demand, gamma, .3);

test('path integral changes continuously as the climb demand reaches −3 degrees', () => {
  assert.equal(integrate(-.012, -3), 0);
  assert.equal(integrate(-.012, -3 - 1e-6), 0);
  assert.ok(Math.abs(integrate(-.012, -3 + 1e-6) + 1e-6/.3) < 1e-12);
  assert.equal(integrate(-.012, -2.99), -.012);
  assert.equal(integrate(.012, -3.1), .012);
});

test('airborne steps end at actuator ramp transitions and the controller tick', () => {
  const ramps = [0,.0025,.0025,.006,.01,.02];
  assert.deepEqual(climbSubstepEnds(.01,.0025,ramps),[.0025,.005,.006,.0075,.01]);
  assert.deepEqual(climbSubstepEnds(.01,.00125,ramps),[.00125,.0025,.00375,.005,.006,.00625,.0075,.00875,.01]);
});

test('integration respects the angle, pitch and accumulated error limits', () => {
  assert.ok(Math.abs(integrate(.012, 5.998) - .002/.3) < 1e-12);
  assert.ok(Math.abs(integrate(.012, 2.998, 12) - .002/.3) < 1e-12);
  assert.ok(Math.abs(integrate(-.012, -1.998, -8) + .002/.3) < 1e-12);
  assert.equal(integrate(-.012, -1, 6, -11.999), -12);
  assert.equal(integrate(.012, 1, 6, 11.999), 12);
});
