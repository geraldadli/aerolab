# Problem 7 · First power-off stall-boundary recovery

Both models start at **12.8°**, with lift equal to the **24.824 N** loaded weight, zero pitch moment and a horizontal flight path. The power stays off. The 250 g payload stays in its aft-centerline position. The model uses the archived mass distribution and computes wing and tail airflow about the loaded center of gravity as the aircraft pitches. [Static starting points](trainer-trim-convergence.md)

For the first **0.12 s**, the test commands a **0.5°** elevator change in the nose-up direction. It then switches to the same angle-of-attack and pitch-rate feedback in both models. The elevator is limited to **45°/s**. Each integration step solves for the wing and tail loads at the current airspeed, angle of attack, elevator position and pitch rate. If it cannot find a nearby solution, it reduces the time step. The main-wing section lift and moment come from the steady increasing-angle SD7037 wind-tunnel measurements. Drag and tail response are modeled. [UIUC wind-tunnel data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT) · [AeroSandbox lifting-line implementation](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/nonlinear_lifting_line.py)

## How recovery is scored

The clock starts when the recovery command begins. The run must hold **−4° to +8° angle of attack**, **at least 8.0 m/s** airspeed, and an **absolute pitch rate of 12°/s or less** together for **0.50 s**. The height loss is the drop below the starting height through the end of that hold. This check allows the power-off aircraft to settle into a descent. It uses symmetric, longitudinal motion.

## Nose response

In all five runs that reached the recovery command, the nose began pitching down within **0.033–0.040 s** of that command. Angle of attack still rose briefly, peaking near **13.10–13.11°**, because the direction of flight changed as well as the nose angle. The completed runs reached a peak nose-down rate of about **21°/s**. The finest-time-step run at eight subdivisions stopped during entry while the nose was still pitching up.

## Recovery time and height loss

| Subdivisions per segment | Maximum time step | Time to confirm recovery | Height lost through confirmation | Outcome |
| --- | ---: | ---: | ---: | --- |
| 4 | 10 ms | 1.830 s | 1.958 m | Passed |
| 4 | 5 ms | 1.825 s | 1.947 m | Passed |
| 4 | 2.5 ms | 1.822 s | 1.942 m | Passed |
| 8 | 10 ms | 1.871 s | 2.035 m | Passed at this step size |
| 8 | 5 ms | — | — | Load solve stopped **0.280 s after the command**, at **11.456°** |
| 8 | 2.5 ms | — | — | Load solve stopped **0.025 s before the command**, at **12.915°** |

The coarser panel model reproduced the result across all three time steps. The finer panel model’s completed run did not survive time-step refinement. In each stopped run, reducing the step further within that run failed to bring the panel-equation residual under the same acceptance limit. The traces retain the last accepted state. All accepted steps passed the force-solve residual, elevator-rate and power-off energy checks. [Full trajectories and stop diagnostics](trainer-power-off-stall-recovery.json)

![Angle of attack, nose pitch rate and height loss for both panel resolutions](assets/trainer-power-off-stall-recovery.png)

**Problem 7 remains open.** This was a shallow excursion of about 0.3° beyond the 12.8° starting state. The run uses steady section data, so the delay in flow separation and reattachment remains unverified. Recovery time and height loss near stall require both numerical agreement and measurements on a matching aircraft.

The load-solver follow-up recovered the missed root during the 2.5 ms entry. The two smaller fine-resolution time steps now reach the same stop during recovery under the original limits. [Fine-panel stop investigation and reruns](trainer-recovery-load-diagnosis.md)

## Reproduce

Run from the AeroLab root in the pinned trainer environment. If GCC is available, the script compiles the aerodynamic equations to speed up the repeated load calculations and cross-checks them against the symbolic evaluator.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-power-off-stall-recovery.json
```
