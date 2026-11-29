# Recovery during a small steady crosswind

Checkpoint: **17 November 2026. All 12 combined cases pass; all 219 software tests pass.** The version 4 trainer, aerodynamic data, controller gains and acceptance limits are unchanged. This adds repeatable verification and plots to the development model.

## What we asked

Can the aircraft recover from a small roll, pitch or yaw push while wind continues from the side, then return close to the runway centreline?

We apply each of the six signed torque pulses in **0.10 m/s wind from each side**. Each pulse lasts from 6.5 to 7 seconds. It applies a physical turning load, not a reset of the aircraft's displayed angle. Each flight continues to 15 seconds.

There are two separate checks:

- **Recover the flight:** compare orientation, rotation rates, speed and climb angle against an undisturbed flight with exactly the same wind and integration settings. All recovery quantities must settle within five seconds after the pulse.
- **Recover the path:** measure position against the fixed runway centreline. Position must be within 10 cm and sideways speed within 5 cm/s within six seconds after the pulse.

Both require a final continuous in-band interval held for at least two seconds through the observation endpoint. Briefly crossing the line does not count. The [fixed test contract](flight-combined-recovery-contract.md) records the complete protocol.

## Results

Times below are measured after the pulse ends. Signed position is left (−) or right (+). These are results at the standard 2.5 ms airborne step. A path time of 0.00 means the path quantities remain within their bounds after the pulse; attitude recovery is still checked separately.

| Wind, 0.10 m/s | Disturbance | Flight recovery | Path recovery | Position at 15 s | Result |
| --- | --- | ---: | ---: | ---: | --- |
| From right | Roll left | 2.63 s | 3.20 s | +2.00 cm | Pass |
| From right | Roll right | 2.55 s | 2.95 s | -1.72 cm | Pass |
| From right | Nose down | 2.61 s | 0.00 s | +0.08 cm | Pass |
| From right | Nose up | 2.45 s | 0.00 s | +0.07 cm | Pass |
| From right | Yaw left | 4.75 s | 4.17 s | +3.84 cm | Pass |
| From right | Yaw right | 4.73 s | 4.10 s | -3.61 cm | Pass |
| From left | Roll left | 2.51 s | 2.62 s | +1.61 cm | Pass |
| From left | Roll right | 2.66 s | 3.37 s | -2.01 cm | Pass |
| From left | Nose down | 2.61 s | 0.00 s | -0.11 cm | Pass |
| From left | Nose up | 2.45 s | 0.00 s | -0.12 cm | Pass |
| From left | Yaw left | 4.72 s | 4.02 s | +3.57 cm | Pass |
| From left | Yaw right | 4.75 s | 4.24 s | -3.88 cm | Pass |

![Recovery relative to the matching undisturbed windy flight](assets/combined-recovery-attitude.png)

The horizontal yellow line is the 0.2° orientation-error limit; the vertical line is the five-second recovery deadline. The shaded interval is the applied pulse. The plotted orientation is one part of the full recovery assessment; rotation rates, speed and climb angle also have to pass.

![Return toward the fixed runway centreline](assets/combined-recovery-path.png)

The green band is ±10 cm from the centreline; the vertical yellow line is the six-second path deadline. Sideways speed is checked separately. Some flights temporarily leave the green band and still recover within the unchanged deadline.

The largest final position error is **3.88 cm** at the standard step. This is a finite-observation model prediction, not measured navigation accuracy.

## Numerical checks and preservation

- All **219 software tests pass**, including six new tests for the combined protocol. Synthetic traces test rejection logic; actual flight evidence comes from the separate numerical verifier.
- Both undisturbed windy references reproduce their previous physical/controller history hashes exactly. All twelve disturbed flights match their reference before the pulse, including stored wind correction.
- Every combined flight passes the existing control, supported-airflow and whole-aircraft runway/corridor/finite-obstacle checks. Trim reset, magnitude, adjustment rate and anti-windup invariants pass. The largest recorded stored correction is **1.458°** and its largest adjustment rate is **0.561°/s**, within the existing ±3° and 1°/s limits. The final bank request remains bounded at ±2°.
- Selected cases were repeated at **2.5, 1.25 and 0.625 ms**: negative yaw with wind from right, positive yaw with wind from left, and positive roll with both winds. These cover each wind's largest orientation excursion, slowest flight/path recovery and the previously problematic right-roll direction.
- All refinement comparisons pass the fixed gates. Largest changes are **0.00556°** in peak orientation error, **0.010 s** in flight recovery, **0.010 s** in path recovery, **0.575 mm** in endpoint position and **0.0000096 rad/s** in endpoint rotation rate.
- The slowest flight recovery across standard and refined runs is **4.76 s** against the **5 s** limit. Yaw has only about **0.24 s** of remaining margin; this does not establish robustness to larger disturbances or winds.
- The existing six calm-disturbance and six standalone-crosswind acceptance reports still pass their source-hash and acceptance checks. Their full flight generators were not rerun for this test-only change. The public assets and separate calm replay remain unchanged.

The [verification report](flight-combined-recovery-verification.json.gz) records source hashes, complete standard trajectories, reference comparisons, all assessments and refinement differences. Fine-step runs retain diagnostics, error histories, endpoints and physical/controller history hashes rather than duplicate full trajectories.

```powershell
npm test
node scripts/verify-combined-recovery.mjs
node scripts/check-combined-recovery-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-combined-recovery.py
```

The acceptance command returns 0 only for current source hashes, a complete matrix, successful numerical verification and all twelve accepted cases. The Python path is local to this workspace. Aerodynamic data continues to use the pinned [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox); no upstream data was changed here.

## Next checkpoint

This completes **combined airborne recovery** within problem 1. Each case starts from the calm takeoff's first-liftoff state with a declared constant airborne wind. It does not test crosswind ground roll, rotation or liftoff, a physical wind-entry transition, gusts, stronger winds, loaded configurations or measured aircraft performance.

The next bounded task is **small steady crosswind from the ground roll through rotation and liftoff**, including wheel forces, runway containment and continuity into climb. Main-app integration and a bounded release check remain after that. Feather remains deferred.
