# Problem 7 · Fine-panel wing-load stops during recovery

I reproduced both archived stops from the **12.8° power-off baseline**. I then froze each failed trial state, including its airspeed, pitch rate and elevator position, and solved the same wing-load equations from several nearby starting points. The original limits were a maximum equation residual of **1 × 10⁻⁷** and a maximum one-solve circulation change of **0.10 m²/s**. Circulation is the solver’s measure of how much each wing strip turns the air to produce lift. [Original time-dependent runs](trainer-power-off-stall-recovery.md)

## Why the solver stopped

| Fine-panel run | What the frozen-state check found |
| --- | --- |
| **5 ms**, 0.280 s after the recovery command | The nearby solution path turned back. The local residual crossed zero at the last accepted state and stayed on one side of zero in the failed trial. The smallest residual from the local least-squares search was **5.72 × 10⁻⁵**. The closest exact alternative found required a **0.1506 m²/s** circulation jump, beyond the existing limit. |
| **2.5 ms**, 0.025 s before the recovery command | The original solve missed a nearby root. The retry found it with a **0.000231 m²/s** circulation change and a residual of **1.41 × 10⁻¹³**. The point passed the original data and control checks. |

The plot shows the last remaining equation after solving the other directions in the system. A zero crossing marks a local solution. Several starting-point searches also checked for alternate roots around each failed trial. This diagnoses the numerical behavior at the sampled states. Near-stall lifting-line studies have also found multiple circulation solutions as the section lift curve turns down. [Frozen-state numerical data](trainer-recovery-load-probes.json) · [Published lifting-line study](https://orbit.dtu.dk/en/publications/relaxation-limits-and-artificial-viscosity-for-lifting-line-simul/)

![Local residuals for the 5 ms and 2.5 ms stops](assets/trainer-recovery-load-roots.png)

## Rerun with the same limits

The retry searches for the nearest tightly converged root after the original solve fails. Every accepted retry still passes the original residual, circulation-change, control and data limits. The 12.8° starting conditions, elevator command, rate limit and recovery criteria are identical to the archived test.

| Subdivisions per segment | Time step | Result after the retry |
| --- | ---: | --- |
| 4 | 10, 5, and 2.5 ms | All three repeat the original trajectories. Recovery confirmation takes **1.82–1.83 s** after the command and **1.94–1.96 m** of height. |
| 8 | 10 ms | Confirms recovery in **1.87 s**, with **2.03 m** of height lost. |
| 8 | 5 ms and 2.5 ms | Both stop **0.280 s after the recovery command**, near **11.456°** angle of attack and **21°/s nose-down**. The 2.5 ms run now completes entry and matches the 5 ms stop. |

The two small-step fine runs have almost identical last accepted states, including about **7.412 m/s** airspeed and **0.020 m** of initial descent. The descent measured at that stop is a partial trajectory. The fine-resolution recovery time and total height loss still depend on the solver’s behavior through this region. **Problem 7 remains open.** [Six rerun trajectories with checked limits](trainer-recovery-load-rerun.json)

A subsequent simulation let circulation respond over time. Both resolutions completed recovery at all three time steps within the circulation limit. [Time-dependent circulation results](trainer-recovery-circulation-memory.md)

## Reproduce the rerun

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-recovery-load-rerun.json --nearby-root-retry
```
