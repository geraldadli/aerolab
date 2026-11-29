# Bounded compensation for steady wind

Checkpoint: **17 November 2026. All six steady-crosswind cases and all six calm disturbance cases pass. All 213 software tests pass.** The original recovery, path, control, airflow and site limits are unchanged. The development trainer is now version `trainer-calm-climb-4`; the public simulator is unchanged.

![Before and after steady-wind compensation, showing the learned correction and bounded bank request](assets/bounded-wind-compensation.png)

*Calculated flight traces, not measured aircraft performance. Green bands show the existing 10 cm centreline limit. The lower plots distinguish the stored correction from the final bank request.*

## What changed

The previous controller needed a continuing position error to hold a bank against steady wind. It stopped drifting but could remain 42 cm beside the centreline. The new controller slowly learns a correction from that position error. Once learned, the correction remains available as the aircraft returns toward the line.

It uses current position error, not the declared wind speed, disturbance timing or a future trajectory. It starts from zero on every airborne run. The path-feedback gains were adjusted to work with this added memory and avoid a late reversal; the original inner attitude gains are unchanged. The previous controller remains selectable and exactly reproducible.

## Bounds and anti-windup

- The stored correction is capped at **±3°** and changes at no more than **1°/s**.
- The **combined bank target remains capped at ±2°**. Stored correction and final bank request are different quantities: feedback can offset part of the correction.
- When the bank target is clipped, the integrator cannot push farther into that limit. When a lateral actuator is saturated or still catching up, trim cannot build; it may unwind toward zero, but cannot cross zero and accumulate the other way while blocked.
- Excess at the trim bound is discarded. There is no hidden unbounded accumulator. Updates are committed only after accepted flight steps.

Synthetic controller tests exercise the bounds, saturation, actuator lag and error reversal. Those are controller-input tests, not stronger-wind or gust flight demonstrations. The [compensation contract](flight-wind-compensation-contract.md) records the exact scope.

## Crosswind results

Signed centreline position is left (−) or right (+). Path settling is measured from airborne initialization while the wind continues. The original rule remains ≤10 cm position, ≤5 cm/s sideways speed, final continuous entry within 6 seconds and at least two seconds in band through the 15-second endpoint.

| Wind | Before compensation | With compensation at 15 s | Path settling | Result |
| --- | ---: | ---: | ---: | --- |
| 0.10 m/s, from right | -6.09 cm | +0.08 cm | 0.01 s | Pass |
| 0.10 m/s, from left | +9.52 cm | -0.12 cm | 0.01 s | Pass |
| 0.25 m/s, from right | -17.90 cm | +0.22 cm | 0.01 s | Pass |
| 0.25 m/s, from left | +21.32 cm | -0.26 cm | 0.01 s | Pass |
| 0.50 m/s, from right | -38.21 cm | +0.44 cm | 3.76 s | Pass |
| 0.50 m/s, from left | +41.61 cm | -0.48 cm | 4.97 s | Pass |

The previous four failures now pass. Every final crosswind position error is **below 0.5 cm**. This is a finite-observation model result, not a claim of exactly zero error or measured navigation accuracy.

## Calm recovery remains accepted

Each new disturbed flight is compared with the new controller's own calm reference. The five-second attitude/rate/speed/climb-angle deadline and all original error limits remain unchanged.

| Disturbance | Attitude recovery after pulse | Path recovery after pulse | Result |
| --- | ---: | ---: | --- |
| Roll left | 2.57 s | 2.98 s | Pass |
| Roll right | 2.60 s | 3.17 s | Pass |
| Pitch down | 2.61 s | 0.00 s | Pass |
| Pitch up | 2.45 s | 0.00 s | Pass |
| Yaw left | 4.73 s | 4.09 s | Pass |
| Yaw right | 4.74 s | 4.17 s | Pass |

Calm yaw recovery is slower than the previous path controller (about 4.74 seconds at the standard step, versus 3.31 seconds), but remains inside the unchanged five-second limit. The finer runs settle at about 4.75 seconds. The new default airborne history therefore differs intentionally; it has not been relabelled as an identical baseline.

## Verification and preservation

- **213 tests pass**, including seven new trim tests. They independently check constant-error integration, signs, magnitude/rate bounds, blocking, reversal, invalid inputs, total-bank clipping and explicit controller selection.
- All twelve standard cases pass supported flight, physical control limits and the whole-aircraft runway/corridor/finite-obstacle checks. No requested-control saturation occurs.
- Trace audits check reset-to-zero, trim magnitude/slew, held-state behavior, actuator-blocked unwinding and total bank bounds on actual flights.
- The largest recorded trim magnitude across the twelve standard cases is **2.227°**; the largest recorded trim adjustment rate is **0.504°/s**, both inside their bounds.

- The original takeoff state/actuator/energy history remains exact. With `steadyWindCompensation: false`, the previous default climb, calm reference, all six calm disturbances and all six crosswinds reproduce exactly: fourteen history-hash comparisons pass. Older allocation-only and legacy modes also remain available.
- Calm climb and finite-site regressions pass. The separate calm 3D replay is regenerated for version 4; public app assets and Firebase deployment remain unchanged.
- Existing selected cases pass at 2.5, 1.25 and 0.625 ms integration steps: negative yaw, positive roll and positive yaw in calm air; both 0.50 m/s winds and −0.10 m/s wind. Acceptance classifications, numerical gates and trim invariants all agree.

Evidence: [current crosswind report](flight-crosswind-verification.json.gz), [current calm recovery report](flight-disturbance-verification.json.gz), [fourteen prior-mode comparisons and unchanged gates](flight-wind-compensation-verification.json), [takeoff and older-mode preservation](flight-lateral-allocation-verification.json), and [historical pre-compensation evidence](flight-before-wind-compensation.json). Current source hashes are recorded in the verification reports; historical hashes identify the earlier checkpoint.

```powershell
npm test
node scripts/verify-wind-compensation.mjs
node scripts/verify-lateral-allocation.mjs
node scripts/verify-climb.mjs
node scripts/verify-flight-site.mjs
node scripts/verify-crosswind-climb.mjs
node scripts/verify-disturbance-recovery.mjs
node scripts/check-crosswind-acceptance.mjs
node scripts/check-disturbance-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-wind-compensation.py
```

Both acceptance commands now return **0**. Implementation: `simulation/runtime/wind-compensation.js`, the paired path profile in `path-guidance.js`, and accepted-step integration in `calm-climb.js`. The existing pinned [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) aerodynamic data and dependencies are unchanged. The Python environment path is local to this workspace.

## Remaining scope

Crosswinds are constant only in an airborne continuation from the calm first-liftoff state. Crosswind takeoff, a realistic wind-entry transition, gusts, mixed crosswind/torque disturbances, stronger winds, sensor errors and measured flight validation remain untested. The synthetic anti-windup checks do not expand that flight envelope. The next bounded test can combine a small crosswind with the existing disturbance cases; this checkpoint does not start it. Feather remains deferred.

## Subsequent checkpoint

[Combined airborne recovery](flight-motion-combined-recovery.md) now passes all twelve ±0.10 m/s wind-plus-disturbance cases without further controller changes. The earlier remaining-scope paragraph above records the state before those tests. Crosswind takeoff is still open.
