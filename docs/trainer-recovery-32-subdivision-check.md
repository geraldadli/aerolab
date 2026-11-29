# Problem 7 · Trainer recovery with 32 subdivisions

The 16-subdivision trainer recovered at every time step. All three 32-subdivision runs stopped early at a section data boundary. This leaves recovery time and total height loss at 32 subdivisions undetermined.

| Maximum time step | 16 subdivisions · recovery time | 16 subdivisions · height lost | 32 subdivisions · last accepted time | Rejected local angle |
| --- | ---: | ---: | ---: | ---: |
| 10 ms | 1.8700 s | 2.039 m | 0.140625 s | 18.692° |
| 5 ms | 1.8650 s | 2.029 m | 0.142188 s | 18.636° |
| 2.5 ms | 1.8625 s | 2.024 m | 0.143125 s | 18.624° |

Recovery time starts at the recovery command, 0.12 s into the run, and ends after the aircraft meets the recovery criteria for 0.50 s. The last accepted times are measured from the start of the simulation. [Archived 16-subdivision results](trainer-recovery-spatial-convergence.md) · [Full 32-subdivision runs and matched comparisons](trainer-recovery-32-subdivision-check.json)

## Setup

The power-off runs use the aft-centerline payload, the same **12.8°** start and elevator command logic, a **one-chord** airflow response, and a **0.10 m²/s** circulation-change limit. The 32-subdivision configuration has 128 main-wing strips and 64 horizontal-tail strips. Its initial balance at 12.8° required **7.774 m/s** and **−6.275°** elevator, yielding **24.824 N** of lift and effectively zero pitch moment.

The fine-mesh solver precomputes how each vortex affects airflow at the wing and tail strips. At four test states on the 16-subdivision grid, the new calculation matched the archived implementation’s loads, flow residuals, and derivatives to within a scaled difference of **5.1 × 10⁻¹⁴**.

## Why the finer runs stopped

A strip of the main wing about **0.34 m from the centerline** reached a local airflow angle above **18.61°**, the upper edge of the SD7037 data used by the model. The aircraft’s overall angle was still about **13.02°** at the last accepted sample. Wing shape and airflow from nearby strips can make the angle seen by a strip differ from the aircraft’s overall angle.

Through the last accepted samples, the largest circulation change was **0.0294 m²/s**, and the largest load-equation error was **4.38 × 10⁻¹⁰** against the **10⁻⁷** limit. The data coverage check ended the runs before the recovery could be measured. The small height change during this partial segment gives no recovery-height estimate.

**Problem 7 stays open.** Recovery on the finer grid and the trainer’s physical stall behavior both remain unresolved.

The next study traced the stop to growing differences between neighboring strips and completed all six matched recovery runs with a numerical correction. [Corrected recovery comparison](trainer-recovery-spanwise-stability.md)

## Reproduce

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' '../../work/trainer-sd7037/recovery-spatial-32.json' `
  --mesh 32 --circulation-memory-chords 1
```
