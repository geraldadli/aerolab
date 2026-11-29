# Problem 7 · Recovery as the wing mesh gets finer

The 16-subdivision model repeats the same **12.8°** power-off case as the archived 4- and 8-subdivision runs. The test uses **10, 5, and 2.5 ms** maximum time steps, the same elevator command, the **one-chord** circulation response, and the **0.10 m²/s** circulation-change limit. Subdivision count is per segment on the main wing and horizontal tail. The payload stays on the aft centerline. [Archived 4- and 8-subdivision runs](trainer-recovery-circulation-memory.md)

The finer grid has its own initial balance. I solved it at **12.5°** and followed the balanced states to **12.8°**. At the start of each run the 16-subdivision model is flying at **7.786 m/s** with **−7.009°** elevator, **24.824 N** of lift, and zero pitch moment. This gives all three resolutions the same starting angle and force balance.

## Recovery time and height loss

All three 16-subdivision runs passed through **11.46°** and completed the **0.50 s** recovery hold. The largest accepted circulation change was **0.04316 m²/s** at the 10 ms step. The recorded trajectories also passed the load-equation, elevator-rate and power-off energy checks.

| Time step | 4 subdivisions · time / height lost | 8 subdivisions · time / height lost | 16 subdivisions · time / height lost |
| --- | ---: | ---: | ---: |
| 10 ms | 1.8500 s / 1.973 m | 1.8900 s / 2.051 m | 1.8700 s / 2.039 m |
| 5 ms | 1.8450 s / 1.963 m | 1.8900 s / 2.050 m | 1.8650 s / 2.029 m |
| 2.5 ms | 1.8425 s / 1.958 m | 1.8875 s / 2.045 m | 1.8625 s / 2.024 m |

## Do the estimates converge?

The change from **4 to 8** subdivisions lengthened recovery by **0.040–0.045 s** and increased height loss by **0.077–0.087 m**. The change from **8 to 16** shortened recovery by **0.020–0.025 s** and reduced height loss by **0.011–0.021 m**. Both differences shrank at every matched time step and reversed direction. The shrinking changes show reduced sensitivity to refinement over the grids tested. A mesh-independent value remains unconfirmed.

At 16 subdivisions, reducing the time step from 10 to 2.5 ms changed confirmation time by **0.0075 s** and height loss by **0.0154 m**. [Full 16-subdivision trajectories and matched comparisons](trainer-recovery-spatial-convergence.json)

The subsequent 32-subdivision runs hit a section data boundary at all three time steps, leaving the finer-grid recovery comparison open. [32-subdivision check](trainer-recovery-32-subdivision-check.md)

![Recovery confirmation time and height loss for each wing resolution and time step](assets/trainer-recovery-spatial-convergence.png)

**Problem 7 remains open.** This is a numerically stable recovery in the tested shallow, symmetric case. The physical stall break, airflow response time and height loss still need trainer-specific measurements.

## Reproduce

For the reported 16-subdivision runs, the native functions were built separately and checked against the same symbolic model at the start. The command below builds them through the standard runner.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' '../../work/trainer-sd7037/recovery-spatial-16.json' `
  --mesh 16 --circulation-memory-chords 1
```
