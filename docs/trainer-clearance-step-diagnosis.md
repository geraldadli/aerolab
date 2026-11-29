# Clearance diagnosis · 2.15 m / 87.5% chord

This diagnosis uses the original climb controller. The [climb limit fix and reranking](trainer-climb-limit-fix.md) record the retest.

The **0.05 m limit still rejects the design under the current controller**. The original and half-size steps differ by about 15.6 cm in the recorded score. Locating the crossing between samples reduces the difference to 8.4–8.5 cm in all three winds. Most of that remaining difference comes from when the climb controller reaches its −3° angle-of-attack target limit.

| Condition | Recorded distance change | Between-sample distance change | Change from halving only the ground step |
| --- | ---: | ---: | ---: |
| Calm | 15.61 cm | 8.37 cm | 0.23 mm |
| 0.10 m/s from right | 15.61 cm | 8.39 cm | 0.45 mm |
| 0.10 m/s from left | 15.61 cm | 8.49 cm | 0.20 mm |

The original run records the first accepted pose at or above 15 m at 11.79 s, and the half-size run records it at 11.80 s. In calm air at the shared 11.79 s sample, the original run has 5.03 mm of height to spare and the finer run is 3.29 mm below the plane. At about 15.25 m/s forward speed, one 10 ms sample represents about 15 cm of runway distance.

All 15 diagnostic runs pass the departure checks. Halving only the airborne step reproduces the 8.4–8.5 cm shift with the exact same climb-entry state. The between-sample estimate uses the swept-site checker's normal pose interpolation, then locates where the lowest part touches the plane. Scalar height interpolation gives the same result at the precision reported here. From the half step to the quarter step, the localized distance shifts by 0.46 mm in calm air, 0.08 mm with wind from the right, and 27.7 mm with wind from the left.

In the calm-air control traces, the original step paused its accumulated climb correction at 3.63, 3.64 and 3.65 s because the commanded angle of attack was at its −3° limit. The finer run kept accumulating correction through those three updates. Small airborne integration differences occur earlier and put the two runs on opposite sides of that controller decision.

An isolated counterfactual held the finer run's accumulated correction on just those three ticks. The finer run still passed departure, and its localized distance moved from 157.90565 m to 157.82288 m. That is **1.07 mm** from the original step's 157.82181 m, down from **83.84 mm** with the same ground step. This identifies the controller decision as the main source of the calm-air shift. The forced holds were a diagnostic intervention on one case and do not define a general controller rule.

Reproduce the 15 unmodified diagnostic runs with the original span and chord study data:

```powershell
node scripts/investigate-trainer-clearance.mjs ../../work/trainer-span-search docs/trainer-clearance-step-diagnosis.json
```

[Diagnostic data](trainer-clearance-step-diagnosis.json) · [Span and chord study](trainer-span-chord-search.md)
