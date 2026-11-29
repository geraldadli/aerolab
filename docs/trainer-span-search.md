# Problem 2 · First trainer span search

The **2.05 m span** reached whole-aircraft 15 m clearance in the shortest distance in all three tested conditions. Compared with the 2.00 m reference, worst-case distance fell by **0.52 m**, mean energy rose by **0.0038 Wh** (0.7%), and the minimum obstacle margin rose by **4.8 cm**. The **1.95 m span** used the least energy among the three search candidates.

## Conditions and scores

The existing catalogue winner, `s2.0-c0.9-p450`, set the centre of the search. Nominal span was the only search variable. All three candidates used the 90% chord setting, 450 W rating, 12-inch propeller, 74 Wh battery and common takeoff/climb controller. Each candidate kept the original centre of gravity by repositioning the battery. The test used the same dry runway, sea-level atmosphere and obstacle for calm air and 0.10 m/s crosswind from either side.

| Nominal span | Wind | Wheels-off distance | Whole-aircraft 15 m distance | Energy to 15 m | Minimum obstacle margin |
| --- | --- | ---: | ---: | ---: | ---: |
| 1.95 m | Calm | 11.28 m | 159.84 m | 0.534 Wh | 0.47 m |
| 1.95 m | From right | 11.28 m | 159.98 m | 0.534 Wh | 0.49 m |
| 1.95 m | From left | 11.28 m | 159.98 m | 0.534 Wh | 0.49 m |
| 2.00 m | Calm | 11.08 m | 159.47 m | 0.538 Wh | 0.53 m |
| 2.00 m | From right | 11.08 m | 159.46 m | 0.538 Wh | 0.53 m |
| 2.00 m | From left | 11.08 m | 159.46 m | 0.538 Wh | 0.53 m |
| 2.05 m | Calm | 11.01 m | 158.95 m | 0.542 Wh | 0.58 m |
| 2.05 m | From right | 11.01 m | 158.94 m | 0.542 Wh | 0.58 m |
| 2.05 m | From left | 11.01 m | 158.94 m | 0.542 Wh | 0.58 m |

All nine runs passed. Distance and energy to 15 m are taken from the same accepted sample, when the lowest part first reaches the 15 m plane for the accepted clearance event. The obstacle margin is the lowest sampled height above the 15 m obstacle while the aircraft overlaps its fore/aft extent. Swept full-aircraft clearance and runway containment are separate acceptance checks. Ranking minimizes worst-case distance to 15 m across the three conditions, with mean energy as a tiebreaker.

For context, the published 1.80 m / 350 W trainer control run took up to 162.79 m and used about 0.523 Wh to the same 15 m plane. The catalogue's older 2D score tracks a different height reference. Use the new 2.00 m 3D run as the direct comparison for the 1.95 m and 2.05 m designs.

## What was recalculated

Each candidate got independently generated low- and normal-speed AeroBuildup coefficient tables with side force and all three rotational moments. Component mass, battery position and the full inertia tensor were recalculated for each geometry. The masses were 2.234, 2.251 and 2.267 kg in increasing span order. The assumed low-speed panels, gear spring/damper loads, and conservative clearance boxes were adapted to the new dimensions and masses. Battery placement and the catalogue's preliminary spar stress screen were applied.

All **960 held-out AeroSandbox comparisons** passed the existing coefficient tolerances. Halving the ground-contact and airborne steps preserved all nine pass results and the span ranking. The largest change in 15 m distance was **0.31 mm**. The research solver reproduced the complete recorded public trainer traces in all three conditions. The 0.52 m gain is a model estimate for this span range. It remains sensitive to the shared assumptions about propulsion, gear, structure and aerodynamics.

## Reproduce

From the repository root, use the pinned environment and regenerate the offline datasets. The runner copies the existing solver into an isolated folder, applies the span-study patch there, and reports the exact input hashes and test results.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
foreach ($span in 'span-195','span-200','span-205') {
  & $python simulation/generate_trainer_span_search.py $span ../../work/trainer-span-search
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
node scripts/run-trainer-span-search.mjs ../../work/trainer-span-search docs/trainer-span-search-results.json
```

[Results and provenance](trainer-span-search-results.json) · [Candidate generator](../simulation/generate_trainer_span_search.py) · [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox)

The follow-up study tests nine span and chord combinations. It reruns this study's 2.05 m winner as the reference at both numerical resolutions. [Span and chord extension](trainer-span-chord-search.md)
