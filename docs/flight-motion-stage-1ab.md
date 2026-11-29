# Item 1 checkpoint — baseline and full 3D motion engine

Completed 16 November 2026: **1A baseline/contract and 1B free rigid-body calculations**. Overall item 1 remains open. The trainer has not been switched to the new engine. No production asset, aerodynamic dataset, UI, service worker or Firebase release was changed.

## What is now implemented

| Stage | Result | Verification |
| --- | --- | --- |
| 1A | Frozen legacy simulator, all default design rankings and seven-condition original/selected traces; explicit units, frames and height definitions | 27 production files byte-matched; 27 rankings and 14 trajectories reproduce the saved reference |
| 1B | Full translation and coupled body rotation, full inertia tensor, quaternion orientation, RK4 stepping and explicit body/world loads | 22 new motion tests pass; reference trajectories, analytic motion, conservation, frame signs and numerical refinement checked |
| Regression | Current trainer, airfoil and wing behavior retained | Full suite: **67 tests passed**, zero failures (43 existing + 2 baseline + 22 motion) |

“Full motion engine” means it calculates the response of a rigid body to supplied forces and moments. It does not yet know the trainer's sideways aerodynamics, aileron/rudder response, ground contacts or control logic. A wind-velocity helper is implemented; crosswind aircraft behavior is not. Quaternion interpolation is implemented and tested; the existing renderer has not been changed to use it.

Subsequent checkpoint: [stage 1C is now implemented and verified](flight-motion-stage-1c.md), with 80 total tests. Use that checkpoint to resume at stage 1D; the 67-test evidence below records the earlier milestone.

## Evidence from stage 1B

The independent Python reference uses AeroSandbox 4.2.10's body-velocity/Euler-angle equations with SciPy DOP853. The new JavaScript engine uses world velocity, quaternions and RK4. Three synthetic cases cover free coupled rotation, rotating body loads with world gravity, and time/state-dependent loads. The reference itself was checked at tighter integration tolerances.

| Check | Observed result | Required threshold |
| --- | ---: | ---: |
| Maximum position difference across 103 reference samples | < 1 × 10⁻¹² m | < 1 × 10⁻⁶ m |
| Maximum velocity difference | < 4 × 10⁻¹³ m/s | < 1 × 10⁻⁶ m/s |
| Maximum body-rate difference | < 2 × 10⁻¹⁴ rad/s | < 1 × 10⁻⁷ rad/s |
| Maximum orientation basis-vector difference | < 4 × 10⁻¹⁴ | < 1 × 10⁻⁷ |
| Torque-free rotational energy relative drift, 10 s at dt 0.01 s | 1.8 × 10⁻¹² | < 1 × 10⁻⁵ |
| World angular-momentum relative drift, same test | 2.5 × 10⁻¹⁰ | < 1 × 10⁻⁵ |
| Error improvement when halving dt 0.04 → 0.02 → 0.01 s | 15.9×, 16.0× | > 8× for each halving |

These tiny differences are numerical agreement on deliberately controlled mathematical fixtures. They are **not** the accuracy of a physical aircraft prediction. NASA check cases and measured trainer validation have not been executed. Full measured-model limitations remain in the [audit](simulation-improvement-audit.md).

The [machine-readable report](flight-motion-verification.json) records actual metrics, versions, thresholds and source hashes. The [motion contract](flight-motion-contract.md) defines all state/load conventions and the frozen gates.

## Files to continue from

| File | Purpose |
| --- | --- |
| [rigid-body.js](../simulation/runtime/rigid-body.js) | Dependency-free motion engine, coordinate/orientation utilities, validated mass properties and off-centre load helper |
| [flight-baseline.test.mjs](../tests/flight-baseline.test.mjs) | Production-byte guard and legacy numerical regression |
| [legacy-trainer-v1.json](../tests/fixtures/legacy-trainer-v1.json) | Frozen baseline; never overwrite to make a regression pass |
| [rigid-body.test.mjs](../tests/rigid-body.test.mjs) | Analytical, frame, mass, conservation, invalid-input and independent-reference tests |
| [reference_rigid_body.py](../simulation/reference_rigid_body.py) | Independent AeroSandbox/SciPy fixture generator |
| [rigid-body-reference-v1.json](../tests/fixtures/rigid-body-reference-v1.json) | Checked-in reference; Node tests do not require Python |
| [verify-rigid-body.mjs](../scripts/verify-rigid-body.mjs) | Supplemental quantitative verification report |

No new package was installed. Tests run using the existing Node environment. Reference generation uses the existing pinned Python environment. The module is plain JavaScript usable by a browser, currently outside `dist` so it is not shipped or invoked by the live app.

## Reproduce the checks

From the source root:

```powershell
node --test tests/flight-baseline.test.mjs
node --test tests/rigid-body.test.mjs
npm test
node scripts/verify-rigid-body.mjs
```

To regenerate the independent fixture deliberately, use the pinned environment, then rerun its tests/report:

```powershell
../../work/aerosandbox-env/Scripts/python.exe simulation/reference_rigid_body.py
node --test tests/rigid-body.test.mjs
node scripts/verify-rigid-body.mjs
```

The Python path is workspace-specific. A fresh environment can use `simulation/requirements-lock.txt`. Source provenance is byte-based; preserve line endings when using the archive or moving files. The baseline capture script is a one-time operation and intentionally refuses to overwrite the existing fixture.

## Historical next gate at the 1A/1B checkpoint — stage 1C

1. Define an explicitly versioned trainer revision with component geometry, full inertia, ailerons and rudder. Keep assumed and measured inputs distinct.
2. Generate side force, roll/yaw moments, control response and rate effects using pinned AeroSandbox. Establish a bounded usable range and direct off-grid checks.
3. Attach that model to the verified engine and test symmetry, control signs, response and unsupported-state failure before adding automatic takeoff/contact in 1D.

Do not invent lateral coefficients or reuse the trainer's pitch-only inertia for all axes. Keep the legacy reference until a deliberate integration milestone. Before a production change, replace the broad byte guard with a documented compatibility policy while retaining its numerical regression fixture. Future model revisions may legitimately alter predictions; record and explain those changes rather than rewriting history.

Resume prompt:

> Read `docs/flight-motion-stage-1ab.md`, `docs/flight-motion-contract.md` and the item 1 plan. Stages 1A/1B are implemented and numerically verified with 67 passing tests; the public simulator remains the existing planar trainer. Start stage 1C: versioned full inertia and lateral aerodynamic/control data. Test that model before proceeding to ground contact and controlled takeoff. Keep Feather deferred and do not claim full 3D trainer flight or measured validation yet.
