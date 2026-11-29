# Problem 7 · Carrying wing loads through the recovery stop

The earlier fine-panel solver stopped near **11.46°** while the nose was coming down. The steady wing equations lost their nearby solution. Switching immediately to the next root found in the search would have required a **0.151 m²/s** circulation jump, beyond the **0.10 m²/s** limit. [Frozen-state diagnosis](trainer-recovery-load-diagnosis.md)

The new offline trial starts at the same balanced **12.8°** state and carries each wing and tail strip’s circulation forward in time. Circulation controls how strongly each strip turns the airflow and produces lift. The model lets it respond to changes in airflow over the time it takes air to cross one local chord, the distance from the leading edge to the trailing edge. This is an assumed response time. Published dynamic-stall models use chord travel time to scale unsteady processes, and the trainer still needs its own measurements. [Dynamic-stall time-scale study](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/all-you-need-is-time-to-generalise-the-gomankhrabrov-dynamic-stall-model/5DAFFF508F0811B159C53499531D1BDB)

The two panel resolutions use the same recovery command and the same section, control and recovery limits. The **0.10 m²/s** guard checks both the full step and changes between midpoint and endpoint. The solver checks the residual of the time integration equation against **1 × 10⁻⁷** and logs the mismatch with steady wing loads separately. This lets the load change continuously through the region where the steady equations stopped.

## Six matched reruns

All six runs passed through **11.46°** and completed the **0.50 s** recovery hold. Times are measured from the recovery command. Height loss is measured from the 12.8° starting state through confirmation.

| Time step | 4 subdivisions, time and height loss | 8 subdivisions, time and height loss |
| --- | ---: | ---: |
| 10 ms | 1.850 s / 1.973 m | 1.890 s / 2.051 m |
| 5 ms | 1.845 s / 1.963 m | 1.890 s / 2.050 m |
| 2.5 ms | 1.8425 s / 1.958 m | 1.8875 s / 2.045 m |

The largest circulation change was **0.0127 m²/s** across all runs, about **13%** of the limit. At the finest step, the finer wing model took **0.045 s** longer and lost **0.087 m** more than the coarser one. With eight subdivisions, changing the time step from 10 to 2.5 ms changed the recovery time by **0.0025 s** and the height loss by **0.0053 m**. All runs passed the elevator-rate, power-off energy and load-equation checks. [Full trajectories and circulation checks](trainer-recovery-circulation-memory.json)

![Both resolutions cross the previous stop, and their circulation changes stay below the limit](assets/trainer-circulation-memory-recovery.png)

**Problem 7 stays open.** The tested circulation response removes the numerical stop in this shallow, symmetric recovery. The response time is an assumption, and the trainer’s physical stall break, airflow reattachment and height loss remain unverified.

The follow-up tested half and twice this response time. Both settings completed recovery at both panel resolutions and all three time steps. [Response-time comparison](trainer-recovery-response-time-sensitivity.md)

The 16-subdivision comparison also completed all three time steps at the one-chord response. Recovery time and height loss changed less from 8 to 16 subdivisions than they did from 4 to 8. [Wing-resolution comparison](trainer-recovery-spatial-convergence.md)

## Reproduce

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/verify-trainer-stall-recovery.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-recovery-circulation-memory.json --circulation-memory-chords 1
```
