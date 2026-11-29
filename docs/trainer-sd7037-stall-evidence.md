# Problem 7 · SD7037 stall evidence and demo handoff

The verified takeoff and the new wind-tunnel comparison are ready for the **29 November 2026** demo cutoff, ahead of the **30 November** project deadline. The 2.15 m SD7037 research trainer uses its documented aerodynamic table limits. Problem 7 stays open for whole-aircraft stall behavior.

## What the wind tunnel showed

The SD7037 trainer replays cover Reynolds numbers of about **199,000–289,000** from rotation through climb. Two clean SD7037 section sweeps from the UIUC Low-Speed Airfoil Test program bracket that range. The study used the increasing-angle part of each sweep and evaluated NeuralFoil at the same measured angles and Reynolds numbers. It used the archived trainer coordinates and the `small` section model used by its AeroBuildup setup. [UIUC Volume 3 clean test data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT) · [Data format](https://m-selig.ae.illinois.edu/pd/pub/lsat/volume03/FORMAT03.TXT)

| Clean test Reynolds number | Measured angle at peak lift | Measured peak lift coefficient | Predicted peak at the sampled angles |
| ---: | ---: | ---: | ---: |
| 197,400 | 10.84° and 11.94° | 1.250 | 1.316 |
| 296,000 | 11.00° | 1.275 | 1.333 |

The predicted section peaks were **5.3%** and **4.5%** higher, respectively. The lift-coefficient error above 8° was about **0.087–0.088 RMS** in these two sweeps. Two lower-Re clean sweeps and a separate upper-surface-covering sweep are also recorded for comparison. The section measurements help locate where this airfoil's lift stops increasing. Whole-aircraft stall still depends on the wing's three-dimensional loading and the rest of the aircraft. The takeoff solver continues to reject aircraft angles outside its **−4° to +8°** data range. [Surface-covering test data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D2.LFT) · [Airflow envelope audit](trainer-airflow-envelope-audit.md) · [Numerical results](trainer-sd7037-stall-evidence.json)

## Departure regression

All six offline SD7037 runs, using the 250 g aft-centerline payload, reproduced the earlier results in calm air and the two 0.10 m/s crosswinds. Both ground/air step pairs (0.50/2.50 ms and 0.25/1.25 ms) passed controlled takeoff with the **11 m/s** trigger and reached **whole-aircraft 15 m clearance**. The largest change in clearance distance was **0.000006 m**, within the **0.05 m** tolerance.

## Demo sequence

1. In **Aircraft Flight**, play a calm takeoff, then select either crosswind. Scrub to the end and show **Departure checks passed**. Open **Flight Details** to show the pose, forces and download control. All three hosted cases displayed the pass result in rehearsal. [Aircraft Flight](https://virtual-aerospace-lab-f22bb.web.app/flight.html)
2. In **Design & weather**, move temperature from 15 °C to 16 °C and run **Optimize for these conditions**. In rehearsal, the distance to 15 m was **50.6 m** for the original and **46.7 m** for the selected design. This is the separate design comparison model. [Design & weather](https://virtual-aerospace-lab-f22bb.web.app/flight-design-lab.html)
3. In **Airfoil Comparison**, select **SD7037**, then choose **Use SD7037 in Wing Fundamentals**. The hosted wing lab loaded the SD7037 section and recalculated its estimate. Use the wind-tunnel table above to explain the scope of the offline section benchmark. [Airfoil Comparison](https://virtual-aerospace-lab-f22bb.web.app/airfoils.html)

Present the hosted fixed-trainer demo and use the offline SD7037 results to explain what is being validated. Problem 4 remains open for matched trainer hardware measurements.

The [spanwise wing study](trainer-sd7037-wing-envelope.md) adds a chart for explaining how the aircraft angle, local wing angle and measured lift peak relate.

## Reproduce the comparison

Run from the AeroLab root in the pinned [trainer environment](trainer-sd7037-controlled-takeoff.md). The original UIUC files can be downloaded from their source under the program's published terms. [UIUC data terms and notices](https://m-selig.ae.illinois.edu/pd.html)

```powershell
$sources = '../../work/trainer-sd7037'
$trial = '../../work/trainer-sd7037-incidence-1deg'
$python = '../../work/aerosandbox-env/Scripts/python.exe'
foreach ($name in 'SD7037D.LFT','SD7037D2.LFT') {
  Invoke-WebRequest "https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/$name" -OutFile "$sources/$name"
}
$winds = @{ calm = '0'; right = '-0.1'; left = '0.1' }
foreach ($side in 'calm','right','left') {
  node scripts/verify-trainer-payload.mjs $trial "$trial/nov29-$side.json" clearance aft-centerline $winds[$side] --airflow-audit
  if ($LASTEXITCODE -ne 0) { throw "Departure replay failed for $side" }
}
& $python scripts/verify-sd7037-stall-evidence.py $sources $trial docs/trainer-sd7037-stall-evidence.json
```
