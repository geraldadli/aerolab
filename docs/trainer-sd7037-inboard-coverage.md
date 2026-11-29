# Problem 7 · Wider inboard wing sections

The inboard wing is wider front-to-back than the tip. At the same airspeed that gives the inboard sections a higher Reynolds number. At the fastest tested climb, the value reached about 324,000 near the centerline, above the 296,000 limit of the original clean model D tunnel data. [Original wing study](trainer-sd7037-wing-envelope.md)

## How the additional evidence works

1. **Read the higher-Re tunnel measurements.** Figure 20 in McGranahan and Selig’s paper shows a separately built SD7037 model F tested at Reynolds 200,000, 350,000, and 500,000. The script reads the plotted vector curves and confirms each series against its legend marker. The highest plotted lift sample was at about **11.3°** in all three sweeps. At 200,000 and 350,000, the plotted samples within 1.5% of the maximum covered approximately **11.3°–12.3°**. That gives the comparison a near-peak band based on the samples and the study’s stated lift measurement uncertainty. [UIUC wind-tunnel paper, Figure 20](https://m-selig.ae.illinois.edu/pubs/McGranahanSelig-2003-AIAA-2003-4067-LRN-Airfoils.pdf#page=12)
2. **Keep both physical test models visible.** Evaluate the same local wing airflow against model D and model F separately. Interpolate each source only within its own Reynolds range. Compare the resulting strip margins in the overlapping range and count newly covered inboard strips.
3. **Check flight and research conditions independently.** Use the fastest climb snapshots from all six accepted departures for coverage. Then hold speed at 15.96 m/s, vary the aircraft angle and show where the model F near-peak band is reached in the offline sweep. This check uses steady wing airflow, with neutral controls and zero body rates.

## What changed

| Fastest climb at about 15.96 m/s | Result in calm air and both crosswinds at both time steps |
| --- | --- |
| Reynolds number along the wing | About 249,000–324,000 |
| Original model D range | Covered 80 of 128 strips |
| Additional model F range | Covered all 128 strips, including the 48 wider inboard strips |
| Nearest new strip to the model F peak | 12.49° below, about 0.39 m from the centerline |

The original and additional test models overlap on the outer part of the wing. The model F peak-angle reference is **0.34°–0.41° higher** there. Each test model retains its own reference in the chart and the report. The comparison fills the Reynolds coverage gap for these snapshots with measurements from another SD7037 specimen. Whole-aircraft stall and tail-flow behavior remain open. [Numerical results](trainer-sd7037-inboard-coverage.json) · [Whole-aircraft investigation](trainer-whole-aircraft-stall.md)

## How to read the chart

![Reynolds coverage near the inboard wing and gap to the measured airfoil peak](assets/sd7037-inboard-coverage.png)

- **Left plot.** The original green dashed line begins about **0.40 m** from the centerline. The orange reference also covers the shaded inboard region. The blue line is the calculated local airflow angle during the fastest calm climb.
- **Right plot.** At the simulator’s **+8°** aircraft-angle boundary, the closest strip is **4.05°** below the lower edge of the near-peak band at 15.96 m/s. In the offline sweep it is still **0.15°** below at **12.0°** aircraft angle and enters the band by **12.5°**. This is a section comparison at a held speed. The simulator’s flight table remains **−4° to +8°**.

## Reproduce

From the AeroLab root, use Python with `pdfplumber` for the vector extraction and the pinned AeroSandbox environment for the wing calculation. The original airfoil geometry and replay setup come from the [wing study](trainer-sd7037-wing-envelope.md).

```powershell
$sources = '../../work/trainer-sd7037'
$trial = '../../work/trainer-sd7037-incidence-1deg'
$python = '../../work/aerosandbox-env/Scripts/python.exe'
$paper = 'https://m-selig.ae.illinois.edu/pubs/McGranahanSelig-2003-AIAA-2003-4067-LRN-Airfoils.pdf'
Invoke-WebRequest $paper -OutFile "$sources/sd7037f-aiaa-2003-4067.pdf"
python scripts/analyze-sd7037-inboard-coverage.py extract-figure "$sources/sd7037f-aiaa-2003-4067.pdf" "$sources/sd7037f-lift-peaks.json"
if ($LASTEXITCODE -ne 0) { throw 'Figure extraction failed' }
& $python scripts/analyze-sd7037-inboard-coverage.py check-wing "$sources/sd7037f-lift-peaks.json" "$sources/sd7037.dat" $trial docs/trainer-sd7037-inboard-coverage.json docs/assets/sd7037-inboard-coverage.png
```
