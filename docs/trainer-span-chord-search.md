# Problem 2 · Trainer span and chord extension

This is the original ranking. The [climb limit fix and reranking](trainer-climb-limit-fix.md) record the latest results.

**2.10 m / 90%** had the shortest worst-case distance among the eligible designs at **158.45 m**. The 2.05 m / 90% reference took up to **158.95 m**. The winner used **0.5454 Wh** on average to reach 15 m and had **0.638 m** minimum obstacle margin.

The 2.10 m / 87.5% design improved all three reported metrics over the reference. It used 0.40 m less runway to reach 15 m, averaged 0.00175 Wh less energy, and gained 4.8 cm of minimum obstacle margin. Among the eligible designs, the 2.05 m / 87.5% design had the lowest average energy use.

The three spans were 2.05, 2.10 and 2.15 m. Chord was 87.5%, 90% or 92.5% of the original wing section lengths. The motor rating stayed at 450 W. The 12-inch propeller, 74 Wh battery, controller, dry runway, sea-level air and departure obstacle followed the first study. Each geometry recalculated the main wing and tail, mass, battery placement and inertia before simulation.

The score minimizes the longest runway distance to full-aircraft 15 m clearance across calm air and 0.10 m/s wind from either side. Energy uses the same sample as that distance. The obstacle margin is the smallest sampled height above the obstacle while the aircraft overlaps its fore/aft extent. The swept-envelope check determines site acceptance. Rows can have computed metrics while failing an eligibility screen.

| Span / chord | Mass (kg) | Assumed spar stress (MPa) | Worst 15 m distance (m) | Mean energy (Wh) | Min. obstacle margin (m) | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 2.05 m / 87.5% | 2.248 | 173.4 | 159.06 | 0.5361 | 0.580 | Pass |
| 2.05 m / 90% | 2.267 | 174.9 | 158.95 | 0.5415 | 0.580 | Pass |
| 2.05 m / 92.5% | 2.287 | 176.4 | 158.86 | 0.5471 | 0.595 | Pass |
| 2.10 m / 87.5% | 2.265 | 178.9 | 158.54 | 0.5398 | 0.629 | Pass |
| 2.10 m / 90% | 2.284 | 180.5 | 158.45 | 0.5454 | 0.638 | Pass |
| 2.10 m / 92.5% | 2.304 | 182.0 | — | — | — | Rotation outside calibrated range |
| 2.15 m / 87.5% | 2.281 | 184.5 | 157.87 | 0.5434 | 0.684 | Failed distance refinement |
| 2.15 m / 90% | 2.301 | 186.1 | — | — | — | Rotation outside calibrated range |
| 2.15 m / 92.5% | 2.322 | 187.8 | — | — | — | Rotation outside calibrated range |

## Results by wind

| Design | Wind | Wheels off (m) | To 15 m (m) | Energy to 15 m (Wh) | Obstacle margin (m) | Result |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| 2.05 m / 87.5% | Calm | 10.97 | 159.06 | 0.5361 | 0.581 | Pass |
| 2.05 m / 87.5% | From right | 10.97 | 159.05 | 0.5361 | 0.580 | Pass |
| 2.05 m / 87.5% | From left | 10.97 | 159.05 | 0.5361 | 0.580 | Pass |
| 2.05 m / 90% | Calm | 11.01 | 158.95 | 0.5416 | 0.582 | Pass |
| 2.05 m / 90% | From right | 11.01 | 158.94 | 0.5415 | 0.581 | Pass |
| 2.05 m / 90% | From left | 11.01 | 158.94 | 0.5415 | 0.580 | Pass |
| 2.05 m / 92.5% | Calm | 11.04 | 158.86 | 0.5471 | 0.596 | Pass |
| 2.05 m / 92.5% | From right | 11.04 | 158.85 | 0.5471 | 0.595 | Pass |
| 2.05 m / 92.5% | From left | 11.04 | 158.85 | 0.5471 | 0.595 | Pass |
| 2.10 m / 87.5% | Calm | 10.90 | 158.54 | 0.5398 | 0.630 | Pass |
| 2.10 m / 87.5% | From right | 10.90 | 158.54 | 0.5398 | 0.629 | Pass |
| 2.10 m / 87.5% | From left | 10.90 | 158.54 | 0.5398 | 0.629 | Pass |
| 2.10 m / 90% | Calm | 10.93 | 158.45 | 0.5454 | 0.640 | Pass |
| 2.10 m / 90% | From right | 10.93 | 158.44 | 0.5454 | 0.639 | Pass |
| 2.10 m / 90% | From left | 10.93 | 158.44 | 0.5454 | 0.638 | Pass |
| 2.10 m / 92.5% | Calm | 10.96 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.10 m / 92.5% | From right | 10.96 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.10 m / 92.5% | From left | 10.96 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 87.5% | Calm | 10.71 | 157.87 | 0.5434 | 0.685 | Pass |
| 2.15 m / 87.5% | From right | 10.71 | 157.87 | 0.5434 | 0.684 | Pass |
| 2.15 m / 87.5% | From left | 10.71 | 157.87 | 0.5434 | 0.687 | Pass |
| 2.15 m / 90% | Calm | 10.74 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 90% | From right | 10.74 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 90% | From left | 10.74 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 92.5% | Calm | 10.89 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 92.5% | From right | 10.89 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |
| 2.15 m / 92.5% | From left | 10.89 | — | — | — | Rotation left fully calibrated aerodynamic conditions. |

## Checks and reproduction

18/27 normal-step cases completed the flight gates. 18/27 passed every normal-step screen. 5/9 designs qualified for ranking. 15/27 run pairs satisfied the existing refinement checks. The eligible ranking was preserved when halving the contact and airborne steps.

The 2.15 m / 87.5% design passed the departure checks at both resolutions. Its recorded 15 m event moved by one 10 ms sample when the integration step was halved, shifting the reported distance by about 0.156 m in each wind. That exceeded the existing 0.05 m limit. The three other exclusions reached wheel separation, then left the fully calibrated aerodynamic range during the takeoff stage in every wind and at both step sizes.

The follow-up diagnosis locates the crossing between samples and isolates the climb controller's limit transition. It still finds an 8.4–8.5 cm difference. [Clearance diagnosis](trainer-clearance-step-diagnosis.md)

The expanded clearance boxes also contained the pinned AeroSandbox surfaces in 972 component and control-setting checks using the mesh inspection method of the fixed trainer.

2,880/2,880 direct held-out AeroSandbox checks met the existing tolerance. The 2.05 m / 90% reference reproduced the previous results at both step sizes, and the fixed public trainer reproduced the three recorded reference trajectories. The spar screen uses the existing 200 MPa assumed stress limit, and the results use the model’s assumed propulsion and gear properties.

Use the same pinned Python environment and run the following from the repository root. The final command uses the existing isolated research solver and creates a separate report.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
foreach ($candidate in 'span-205','s205-c875','s205-c925','s210-c875','s210-c900','s210-c925','s215-c875','s215-c900','s215-c925') {
  & $python simulation/generate_trainer_span_search.py $candidate ../../work/trainer-span-search
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
node scripts/run-trainer-span-search.mjs ../../work/trainer-span-search docs/trainer-span-chord-search-results.json --extended
```

[Detailed results and provenance](trainer-span-chord-search-results.json) · [First span study](trainer-span-search.md) · [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox)
