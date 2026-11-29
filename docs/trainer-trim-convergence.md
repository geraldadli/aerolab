# Problem 7 · Why the trim solver stops near 14°

The check starts at **12.8°**, near the loaded 2.15 m SD7037 trainer’s power-off 1 g minimum. It uses the same 250 g aft-centerline payload, **24.824 N** weight, calm air, zero rotation, and increasing-angle wind-tunnel curves as the prior stall calculation. A valid point still has to carry the loaded weight, balance pitch about the center of gravity, and satisfy the measured main-wing section and elevator ranges. [Power-off 1 g baseline](trainer-power-off-level-stall.md) · [UIUC SD7037 test data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT)

The original solver stepped through prescribed aircraft angles and used the last solution as its starting guess. The convergence check also follows the solution path while allowing the angle itself to move. If the path turns back, this method can follow it toward decreasing angle and verify that lift and pitch still balance there. The same trace can reveal whether a successful fixed-angle solve has jumped to a different solution. [Numerical continuation method](https://epubs.siam.org/doi/10.1137/060654384)

## Both resolutions from the 12.8° baseline

| Subdivisions per segment | Airspeed at 12.8° | What happened on the connected trace | Fixed-angle solve at 14° |
| --- | ---: | --- | --- |
| 4 | 7.7185 m/s | First turned back near **13.226°** | Found another balanced solution |
| 8 | 7.7456 m/s | Turned near **13.27°**, then used up the permitted step reductions at **13.730°** | Failed to converge |

The coarse resolution produced two balanced solutions at exactly 14°. The archived solve found **7.960 m/s** at **−7.655°** elevator. The fixed-angle replay here found **8.053 m/s** at **−8.515°**. Both satisfy the same lift and pitch equations. This confirms that a fixed-angle sweep can change solutions as it moves up in angle. Multiple solutions near stall are a known behavior of nonlinear lifting-line models. [NASA post-stall modeling study](https://ntrs.nasa.gov/api/citations/20050207439/downloads/20050207439.pdf?attachment=true)

## What caused the fine solver gap at 14°

Starting separately from the later **13.75°** balanced state, I followed each resolution with two continuation step sizes. The coarse traces reached the **14.30°** end of the test window. The fine traces both passed **14°** and turned back, with highest sampled angles of **14.2151°** and **14.2147°**. At the turn, the finer trace called for about **−10.76°** elevator, inside the **−12° to +5°** range. The most affected main-wing strip was about **0.44 m from the centerline**, where the measured lift curve was falling. All strips remained within the measured section grid.

The direct solve at 14° gets stuck while solving for wing circulation, speed, and elevator together. Following the solution path through the changes in wing loading finds balanced points on both sides of 14°. The gap is therefore a numerical branch-following problem in this model. The trace from 12.8° and the later 13.75° trace remain distinct in the recorded evidence. [Full solutions and residuals](trainer-trim-convergence.json)

![Elevator vs angle of attack for both panel resolutions, with separate traces from 12.8° and 13.75°](assets/trainer-trim-convergence.png)

**Problem 7 stays open.** The calculation verifies static balance and shows where the solution paths become difficult to follow. The physical stall break, which path the trainer takes over time, and recovery time and height loss remain unverified.

The time-dependent follow-up found consistent recovery across three time steps with four subdivisions. The model with eight subdivisions completed the 10 ms run and stopped early at both smaller steps. [First power-off recovery results](trainer-power-off-stall-recovery.md)

## Reproduce

Run from the AeroLab root in the pinned trainer environment.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/diagnose-trainer-trim-convergence.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-trim-convergence.json
```
