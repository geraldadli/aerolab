# Small climb-disturbance test contract

17 November 2026. Test the existing controller; do not tune its gains or expand the supported aerodynamic envelope to force a pass.

## Excitation

At 6.5 s, after the reference run establishes sustained climb at 6.22 s, apply one external moment about a body axis. Test roll, pitch and yaw independently, with both signs. The pulse lasts 0.5 s and has a smooth sin-squared shape, zero at both ends. Peak torque equals that axis's diagonal inertia multiplied by 0.5 rad/s². That is a nominal acceleration scale, not a prescribed aircraft angle or rate; the full coupled dynamics determine the response.

The six cases share mass, atmosphere, controller gains, achieved actuator dynamics and initial takeoff history with an undisturbed reference. The disturbance is added to external moments at every RK stage. It is not supplied to the controller as a feed-forward cancellation term. No pose/velocity reset occurs. The pulse is an artificial diagnostic input, not a wind gust, turbulence, servo fault or sensor-error model.

Observe through at least 15 s from the beginning of the takeoff. The undisturbed default run still stops at its original clearance checkpoint; the longer observation is an explicit test option.

## Recovery gates fixed before assessment

Compare each accepted 10 ms sample with the undisturbed trajectory at the same time. The attitude error is the relative quaternion's rotation vector in reference-body axes. Angular-rate error compares the two vectors in world coordinates, avoiding comparison of vectors in differently rotated frames.

| Quantity | Acceptance gate |
| --- | --- |
| Attitude error, three-axis norm | ≤0.2° |
| Angular-rate error, three-axis norm | ≤0.5°/s |
| Airspeed difference | ≤0.25 m/s |
| Flight-path-angle difference | ≤0.25° |
| Settling time after pulse ends | ≤5 s |
| Time remaining inside all gates | At least 2 s, and no later exit before the observation ends |
| Demonstrated disturbance | Selected-axis peak attitude error ≥0.05° |
| Controls | Achieved positions and slew rates stay within existing limits; no requested-control saturation after pulse start |
| Aero / flight / site | Supported airflow throughout, completed climb mission and observation, plus the existing finite-obstacle and whole-envelope runway/corridor checks |

Settling time is measured from the end of the pulse to the start of the final continuous in-band interval. A brief crossing through zero does not count as recovery. If a run stops at a model boundary, the shortened trace cannot receive a recovery pass.

Position differences are reported independently. The current controller holds attitude/climb guidance; it does not command a return to the original lateral position. A small persistent displacement must not be hidden behind the word “recovered.”

## Numerical and reporting checks

Preserve the original default trajectory and the history before excitation. Check the pulse's sign, endpoints, peak and analytical integral; include an analytical rigid-body torque fixture. Compare all six cases against a matched undisturbed run. Refine the case with the largest attitude excursion and the first failed recovery case, if any, at 2.5, 1.25 and 0.625 ms, using a matching reference at each step size. Fixed refinement gates: peak attitude error difference ≤0.02°, settling-time difference ≤0.02 s, terminal coordinate difference ≤0.02 m, and terminal angular-rate difference ≤0.002 rad/s. This refinement claim applies to the selected cases, not an exhaustive stability envelope.

Report failures without changing gates after seeing results. Small successful disturbances establish recovery only for those tested inputs and conditions. They do not establish crosswind capability, stall recovery, realistic gust response or measured handling qualities.

## Allocation correction checkpoint

The right-roll correction preserves the original default history in an explicit legacy mode and preserves the first-liftoff history exactly in the corrected mode. The corrected climb has its own matching undisturbed reference; pre-pulse traces must match that reference exactly. All numerical and recovery gates above remain unchanged. Always refine the original right-roll failure as well as the largest-excursion case, even when every corrected case passes. See the [correction checkpoint](flight-motion-lateral-recovery-fix.md).

## Return-to-path extension

The [path contract](flight-path-contract.md) adds absolute centreline position and lateral-velocity gates. Every original recovery threshold above is unchanged. Match each guided run to a guided calm reference. Refine the slowest path-return case in addition to the largest excursion and original right-roll failure. Current results and preserved prior modes are documented in the [path checkpoint](flight-motion-return-to-path.md).
