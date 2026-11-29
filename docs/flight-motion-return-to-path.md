# Return to the flight path

Historical path-guidance checkpoint: **17 November 2026. All six disturbances pass both the existing recovery rules and the new return-to-path checks. All 199 software tests pass.** This is the separate development trainer, version `trainer-calm-climb-3`; the public simulator is unchanged.

![Right-roll sideways position, sideways speed and attitude before and after path guidance](assets/return-to-path-verification.png)

*Calculated model results, not flight measurements. Green bands show the new path limits. The yellow dotted deadline is the unchanged attitude-recovery deadline; the blue dotted deadline is the additional position-recovery deadline. Each attitude trace uses its own matching calm reference.*

Subsequent controller: [bounded steady-wind compensation](flight-motion-wind-compensation.md), version 4. The numbers and plot below preserve the earlier version-3 path controller; the current full reports and replay use the newer controller.

## The missing behavior

The previous controller straightened the aircraft, but it did not tell it to fly back toward the runway centreline. After a right-roll disturbance, the trainer ended **1.43 m right of that line**, still moving sideways. Its displacement relative to the old calm flight was 1.20 m; these are different measurements.

Now the controller requests a small bank toward the line and starts braking the sideways motion using current position, velocity, bank and roll rate. At 15 seconds the right-roll flight is **3.56 cm right of the centreline**, moving toward it at **0.66 cm/s**. Its extra displacement relative to the new calm flight is **1.85 cm**. The calm flight itself finishes 1.71 cm right of the line; this is bounded tracking, not mathematically exact zero error.

## What counts as returning

The target is **world y = 0**, the fixed straight runway centreline continued into climb. It is not the old calm trajectory, which already drifted slightly. Guidance is active continuously after first liftoff. It receives no disturbance timing or future reference data and never moves the aircraft by editing its position or orientation.

The [path contract](flight-path-contract.md) adds distance **≤10 cm**, sideways speed **≤5 cm/s**, entry into their final continuous band within **6 seconds after the pulse**, and a hold of **at least 2 seconds through the 15-second endpoint**. A fast crossing of the line is not a pass. These additional position gates do not extend the original **five-second attitude/rate/speed/climb-angle recovery deadline** or relax any existing threshold.

| Disturbance | Attitude recovery after pulse | Path recovery after pulse | Final position from centreline | Both checks |
| --- | ---: | ---: | ---: | --- |
| Roll left | 2.76 s | 3.14 s | -0.13 cm | Pass |
| Roll right | 2.76 s | 3.97 s | +3.56 cm | Pass |
| Pitch down | 2.61 s | 0.00 s | +1.72 cm | Pass |
| Pitch up | 2.45 s | 0.00 s | +1.71 cm | Pass |
| Yaw left | 3.31 s | 4.58 s | -1.09 cm | Pass |
| Yaw right | 3.31 s | 5.11 s | +4.51 cm | Pass |

Signed final position means left (−) or right (+). Pitch cases are already inside the path band when the pulse ends, hence 0.00 s. All six flights remain inside supported airflow/control ranges, have no requested-control saturation, and pass the existing full-aircraft runway, corridor and finite-obstacle checks.

## How steering stays bounded

The new outer guidance loop requests at most **±2° bank**. Position and velocity terms point it back toward the line; bank and roll-rate feedback prevent a late reversal. Its initial gain design uses a small-angle approximation of sideways acceleration and roll response. Acceptance comes from the nonlinear full-flight runs below, not from assuming that approximation is exact.

The existing inner attitude gains, nonlinear lateral allocation, actuator positions/rates, torque pulses, mission limits and aerodynamic data are preserved. Guidance adds a roll-acceleration request through the full inertia matrix, including its coupled yaw moment. The physical actuator model still limits how fast aileron and rudder actually move. Unreachable allocation targets and unsupported flight states remain explicit failures.

The first position/velocity-only trial returned near the line but missed the unchanged attitude deadline. Adding bank/rate feedback produced a bounded response that satisfies both sets of rules. No threshold was relaxed to accept it.

## Verification and preservation

- **199 software tests pass.** Eight new tests cover steering direction, braking feedback, target bounds, inertia coupling, immutable inputs, explicit legacy selection and rejection of transient, late, unsupported, missing or nonfinite path recovery.
- State, actuator and energy histories through the original first-liftoff checkpoint match exactly. Both prior complete default climbs reproduce exactly: `returnToPath: false` selects the allocation-only version 2; `lateralAllocation: 'legacy'` selects version 1 with path guidance off.
- Calm climb, whole-envelope 15 m clearance and the six finite-site regression scenarios pass. The separate calm 3D replay is regenerated from version 3. Existing public assets and Firebase deployment are unchanged.
- All six disturbances run against a matching calm reference. Their pre-pulse histories match exactly. Refinement uses 2.5, 1.25 and 0.625 ms airborne steps for negative yaw (largest excursion), positive roll (earlier failure), and positive yaw (slowest path return). Both recovery classifications agree at every selected resolution.

Maximum differences across those comparisons: 0.005330° peak attitude, 0.000 s attitude settling, 0.010 s path settling, 0.000549 m terminal coordinate and 0.00000548 rad/s terminal rate. All meet their fixed gates.

Evidence: [full recovery and path report](flight-disturbance-verification.json.gz), [baseline preservation](flight-lateral-allocation-verification.json), [climb verification](flight-climb-verification.json), [finite-site verification](flight-site-verification.json), and [historical pre-guidance assessments](flight-before-path-guidance.json). Historical hashes identify the earlier checkpoint; current reports bind the current source.

```powershell
npm test
node scripts/verify-lateral-allocation.mjs
node scripts/verify-climb.mjs
node scripts/verify-flight-site.mjs
node scripts/verify-disturbance-recovery.mjs
node scripts/check-disturbance-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-disturbance-recovery.py
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-path-recovery.py
```

The acceptance command now requires both six-case sets to pass and returns 0. The Python environment path is workspace-specific. Source: `simulation/runtime/path-guidance.js`, `path-recovery.js`, and `calm-climb.js`. The existing pinned aerodynamic data still comes from [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox); no new aerodynamic dataset or dependency was introduced.

## What remains open

This accepts six small artificial torque disturbances on the fixed empty trainer in calm sea-level air, using perfect state information. It does not establish crosswind/gust behavior, sensor accuracy, large-disturbance/stall recovery, obstacle avoidance, payload-dependent balance or measured aircraft handling. The target is a straight centreline, not arbitrary curved route following. Wider conditions and production integration need their own bounded verification. Feather remains deferred.

Subsequent checkpoint: [small steady-crosswind climb tests](flight-motion-steady-crosswind.md). The calm results above remain unchanged; persistent wind exposes a separate tracking limitation.
