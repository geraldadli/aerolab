# Trainer climb limit and revised ranking

The **2.15 m span / 87.5% chord** trainer now passes the 0.05 m clearance-distance check in calm air and both crosswinds. It ranks first at both step sizes. Its worst-case distance to whole-aircraft 15 m clearance is **158.03 m**, about **0.42 m shorter** than the 2.10 m / 90% runner-up.

The old controller could add a full tick of accumulated climb correction or none at all near the −3° angle-of-attack command limit. The revised controller adds only the correction that fits before the limit and allows corrections back toward the usable range. The airborne solver also ends a step when a moving actuator reaches its target, where the actuator’s motion changes from moving to holding. Limiting the correction alone still left the recorded crossing one sample apart. [Original diagnosis](trainer-clearance-step-diagnosis.md)

## Clearance retest

| Wind | Standard step (m) | Half step (m) | Recorded difference (mm) | Between-sample difference (mm) |
| --- | ---: | ---: | ---: | ---: |
| Calm | 158.02608 | 158.02602 | 0.057 | 1.56 |
| 0.10 m/s from right | 158.02178 | 158.02162 | 0.164 | 3.83 |
| 0.10 m/s from left | 158.02126 | 158.02126 | 0.002 | 0.08 |

In all six flights, wheels lifted at about 10.71 m and the first recorded sample with the whole aircraft above 15 m was at 11.80 s. The same 50 mm limit still applies to the first accepted recorded sample. The between-sample check used the swept-site pose interpolation to locate the crossing and confirm the agreement between those samples.

## Ranking

| Span / chord | Worst 15 m distance (m) | Mean energy to 15 m (Wh) | Minimum obstacle margin (m) |
| --- | ---: | ---: | ---: |
| **2.15 m / 87.5%** | **158.026** | **0.5436** | **0.677** |
| 2.10 m / 90% | 158.448 | 0.5454 | 0.638 |
| 2.10 m / 87.5% | 158.542 | 0.5398 | 0.629 |
| 2.05 m / 92.5% | 158.858 | 0.5471 | 0.595 |
| 2.05 m / 90% | 158.946 | 0.5415 | 0.580 |
| 2.05 m / 87.5% | 159.056 | 0.5361 | 0.580 |

All nine candidates ran in three winds at both step sizes. The same six designs qualified and ranked in the same order at both resolutions. The other three left the calibrated aerodynamic range during rotation at both resolutions. The runner verified all nine prior aerodynamic data hashes and matched all three saved public-trainer reference trajectories. The fix is in the offline research solver.

The maximum ground and air steps were 0.50 ms and 2.50 ms, then 0.25 ms and 1.25 ms. The controller and recording interval stayed at 10 ms. Run from the AeroLab repository root with the [original study’s candidate data](trainer-span-chord-search.md).

```powershell
node --test tests/climb-limit-integration.test.mjs
node scripts/run-trainer-span-search.mjs ../../work/trainer-span-search docs/trainer-climb-limit-ranking.json --extended --stabilize-climb-limit
```

[Full results and source hashes](trainer-climb-limit-ranking.json) · [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox)
