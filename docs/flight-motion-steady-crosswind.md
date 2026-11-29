# First steady-crosswind climb tests

Historical pre-compensation checkpoint: **17 November 2026. 206 software tests pass. Calm disturbance acceptance remains 6/6; crosswind path acceptance is 2/6.** The four failures remain visible. Guidance and acceptance limits were not changed.

![Crosswind climb: sideways motion slows, but stronger winds leave a persistent offset](assets/steady-crosswind-climb.png)

*Computed model predictions. Green bands show the existing 10 cm position and 5 cm/s sideways-speed limits. Each row compares the same wind strength from opposite sides. A small sideways speed does not make an off-centre flight pass.*

Superseded by [bounded steady-wind compensation](flight-motion-wind-compensation.md): all six now pass. The numbers and plot below preserve the original failure. Commands and the current full report now use version 4; use `steadyWindCompensation: false` to reproduce this earlier controller. [Historical assessments and traces](flight-before-wind-compensation.json) retain the original evidence.

## The question

Can the current trainer climb along the runway centreline while a small wind continuously pushes across it? We tested **0.10, 0.25 and 0.50 m/s from each side**. Even the largest is only 1.8 km/h: this is a deliberately small initial test range.

Each experiment starts from the same calm first-liftoff state at about 3.22 seconds, with constant world-axis wind throughout its airborne continuation. Earlier takeoff samples are calm setup history. The aircraft's position, ground velocity and actuator state are preserved at initialization. This is not a crosswind takeoff test or a realistic gust/wind-entry transition. The [test contract](flight-crosswind-contract.md) defines that boundary.

## Results at 15 seconds

| Wind speed | Direction | Centreline offset | Sideways speed | Path result |
| --- | --- | ---: | ---: | --- |
| 0.10 m/s | From right | -6.09 cm | -0.017 cm/s | Pass |
| 0.10 m/s | From left | +9.52 cm | +0.044 cm/s | Pass |
| 0.25 m/s | From right | -17.90 cm | -0.069 cm/s | **Path fail** |
| 0.25 m/s | From left | +21.32 cm | +0.097 cm/s | **Path fail** |
| 0.50 m/s | From right | -38.21 cm | -0.186 cm/s | **Path fail** |
| 0.50 m/s | From left | +41.61 cm | +0.216 cm/s | **Path fail** |

Positive position/speed means right; negative means left. Both 0.10 m/s cases remain inside the path band from the first recorded airborne sample. The +0.10 m/s result has only **4.8 mm of final position margin** against the 10 cm limit. That narrow numerical pass is not a robust operating limit or measured aircraft capability.

All six flights complete the 15-second observation, sustain climb, remain inside calibrated airflow and control limits, and pass full-aircraft runway/corridor/finite-obstacle checks. No requested-control saturation occurs. The largest recorded sideslip is about **2.03°** within the existing ±3° data range, and the largest recorded bank is about **0.67°**. These peaks describe accepted recorded samples, not hypothetical rejected states.

The four stronger-wind cases fail because their **position remains outside 10 cm**, even though sideways speed becomes small. They never enter a final continuous path band. Obstacle clearance does not override this failure.

## Why the controller stops beside the line

The current path guidance uses position, sideways velocity, bank and roll rate. A persistent wind needs a persistent steering correction. With this controller, a nonzero position error helps maintain that correction, so the aircraft can settle beside the line rather than on it. The nearly stationary but displaced traces show that behavior.

This is different from the earlier temporary torque pulses, where the disturbance ends. The guidance has no persistent wind-trim correction or lateral position integrator. The controller was intentionally left unchanged for this matrix; increasing a pass threshold would hide the issue.

## What was implemented and verified

- Added an opt-in `climbCrosswindMs` experiment, bounded to ±0.50 m/s, with a declared airborne start and constant wind vector. Zero wind preserves the original path exactly. Nonzero cases require the full 15-second observation.
- Air loads, control calculation, nonlinear allocation, propulsion and airspeed consistently use the airborne wind. Path position and sideways speed stay ground-referenced. Unit checks include a translated-airmass comparison: shifting aircraft velocity and wind together leaves the air-relative control calculation unchanged.
- All **206 tests pass**, including seven new wind/acceptance tests. Invalid wind settings, ground-phase environment overrides, missing observations, late or transient recovery, persistent offsets, saturation and control-rate violations reject appropriately.
- The calm reference and all six calm disturbed state/actuator/energy histories match their pre-crosswind hashes exactly. The original first-liftoff history and both earlier climb modes are also preserved. The calm acceptance command remains green.
- Rechecked acceleration, rotation, liftoff, sustained climb, whole-envelope 15 m clearance and the finite-site regression cases. The public simulator and Firebase release are unchanged.
- Both signs of 0.50 m/s and the accepted −0.10 m/s case were compared at 2.5, 1.25 and 0.625 ms airborne steps. Pass/fail classifications agree at every selected resolution. No never-settled case was assigned an artificial settling time.

Maximum refinement differences: 0.000535 m terminal coordinate and 0.00000815 rad/s terminal rate; the accepted case's sampled settling time is unchanged within floating-point precision. These meet the fixed numerical gates.

Evidence: [crosswind report](flight-crosswind-verification.json.gz), [unchanged calm recovery report](flight-disturbance-verification.json.gz), [baseline preservation](flight-lateral-allocation-verification.json), [takeoff report](flight-takeoff-verification.json), [climb report](flight-climb-verification.json), and [site report](flight-site-verification.json). Current reports include source hashes.

```powershell
npm test
node scripts/verify-crosswind-climb.mjs
node scripts/check-crosswind-acceptance.mjs
node scripts/verify-disturbance-recovery.mjs
node scripts/check-disturbance-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-crosswind-climb.py
```

Numerical verification returns 0. The separate **crosswind acceptance command intentionally returns 2**, because four flight cases fail path acceptance. The calm acceptance command returns 0. Software-test success and aircraft acceptance remain separate.

Implementation: `simulation/runtime/climb-crosswind.js`, `crosswind-assessment.js`, the airborne environment option in `calm-climb.js`, and consistent environment use in `calm-takeoff.js`. Aerodynamic data remains the existing pinned [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) dataset. No dependencies or aerodynamic/control limits were expanded.

## Next objective at this historical checkpoint

Add a bounded steady-wind compensation mechanism, such as a lateral trim integrator with anti-windup, then retest this exact matrix and the six calm disturbances without relaxing limits. The controller must remove the persistent offset while preserving transient recovery and avoiding control saturation. This checkpoint identifies that work; it does not implement the fix.

Crosswind ground handling/takeoff, simultaneous crosswind plus torque disturbances, realistic wind-entry changes, gusts, stronger winds, sensor errors and measured aircraft validation remain separate work. Feather remains deferred.
