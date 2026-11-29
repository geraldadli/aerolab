# Problem 7 · Why the fine wing grid stopped recovery

The original 32-subdivision solver passed its numerical tolerance and still stopped. Its predicted airflow angle alternated sharply across adjacent strips. At the rejected step, three neighboring strips saw **9.84°, 18.69°, and 8.65°**. At the balanced start those same strips were within **0.02°** of each other. The strip at 18.69° exceeded the measured-data limit of 18.61°. [Original 32-subdivision runs](trainer-recovery-32-subdivision-check.md)

I held the airframe at the 12.8° starting state and checked whether small changes in strip circulation decay or grow. At 32 subdivisions, **17** patterns grow in the original equations. The strongest one doubles in about **10.5 ms** and peaks two strips away from the stop. The observed alternating strip loads and the narrow growing pattern explain why refining the time step alone left the stop in place.

## What the correction changes

The research solver adds a circulation exchange between neighboring strips on the main wing. The exchange damps abrupt differences and weakens toward the wingtip. Each amount removed from one strip enters the neighboring strip, accounting for strip width. The tail, airfoil data, and supported angle limits use the original equations. A fixed **40 mm** smoothing length is used at both resolutions. This length is an uncalibrated numerical parameter. Published nonlinear lifting-line work uses related spanwise smoothing to control oscillating solutions near stall. [Simonet et al., preprint](https://doi.org/10.21203/rs.3.rs-3955527/v1)

Each mesh starts at **12.8°** with lift equal to the loaded weight and pitch moment near zero. The elevator command, one-chord response, and **0.10 m²/s** circulation-change limit remain in effect. With smoothing, all small circulation disturbances at the 32-subdivision starting state decay in the fixed-airframe calculation.

## Recovery time and height lost

All six simulations completed the **0.50 s** recovery hold. The time shown starts at the recovery command, and height loss is measured from the starting altitude through confirmation.

| Maximum time step | 16 subdivisions · time / height lost | 32 subdivisions · time / height lost |
| --- | ---: | ---: |
| 10 ms | 1.8900 s / 2.069 m | 1.8900 s / 2.087 m |
| 5 ms | 1.8900 s / 2.069 m | 1.8850 s / 2.076 m |
| 2.5 ms | 1.8875 s / 2.064 m | 1.8825 s / 2.071 m |

At 2.5 ms, doubling the number of subdivisions changes recovery time by **5 ms** and height loss by **7.1 mm**. At 32 subdivisions, halving the step from 5 to 2.5 ms changes recovery time by **2.5 ms** and height loss by **5.3 mm**. These are close results for the tested symmetric maneuver with the numerical correction enabled.

At 32 subdivisions and 10 ms, changing the smoothing length from **30 to 50 mm** keeps the recovery time at **1.8900 s** and changes the height loss by less than **3 mm**. Across the six matched runs, the largest circulation change is **0.0121 m²/s** and the largest normalized equation error is **1.86 × 10⁻¹⁰**. All six pass the power-off energy, supported airflow range, and elevator limits. The regular command-line solver independently reproduces the accelerated 32-subdivision run at 10 ms. [Full trajectories and verification results](trainer-recovery-spanwise-stability.json)

**Problem 7 stays open for physical validation.** The estimate of **about 1.88 s and 2.07 m** applies to this shallow, symmetric, power-off simulation. Trainer measurements are still needed for the real stall break, flow reattachment, and recovery height.

The first comparison with recorded flight measures recovery time and height loss on a Sport Cub and checks an Avistar trainer’s published stall trace. [Recorded flight benchmark](trainer-physical-recovery-benchmark.md)

## Reproduce

Use `--mesh 16` or `--mesh 32`, and optionally `--step-ms 10`, `--step-ms 5`, or `--step-ms 2.5` to run one time step at a time.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' '../../work/trainer-sd7037/recovery-stable-32.json' `
  --mesh 32 --circulation-memory-chords 1 --spanwise-smoothing-m 0.04
```
