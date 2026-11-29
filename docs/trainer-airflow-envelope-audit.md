# Problem 7 · What the trainer's airflow model supports

Six offline replays used the 2.15 m SD7037 trainer with a 250 g package on the centerline, 150 mm behind the unloaded balance point. The replays covered calm air and a steady 0.10 m/s wind from each side, with ground and air steps of 0.50/2.50 ms and 0.25/1.25 ms. The 9,006 airflow readings came from the solver's recorded samples, spaced 10 ms apart. Angle of attack is the angle at which the air meets the aircraft's reference direction.

| Flight phase | Airspeed | Angle of attack | Which airflow model it used |
| --- | ---: | ---: | --- |
| Ground roll | 0–10.96 m/s | 0° to 0.15° when defined | Approximation → blend → AeroSandbox table |
| Rotation | 11.00–11.58 m/s | 0.12° to 1.03° | AeroSandbox table at every sample |
| Liftoff and initial separation | 11.61–12.78 m/s | 0.53° to 1.44° | AeroSandbox table at every sample |
| Climb through the 15 s replay | 12.79–15.96 m/s | −1.75° to 0.52° | AeroSandbox table at every sample |

In calm air the table first contributed at **1.13 m/s** and supplied all aerodynamic loads at **1.17 m/s**. In both crosswinds the corresponding speeds were **1.91 m/s** and **2.43 m/s**. Early in the roll, sideways flow kept the trainer outside the table's usable range even after it reached the minimum Reynolds number, the airflow quantity that scales with speed for this aircraft and atmosphere. The early approximation is expected during ground roll. Each replay reached rotation with the **11 m/s** trigger and passed whole-aircraft **15 m clearance**. The largest clearance-distance difference after halving the time steps was **0.000006 m**, within the **0.05 m** tolerance. Flight results exactly matched the saved aft-centerline replays. [Payload checkpoint](trainer-payload-position.md)

## Boundary probes

| Boundary | What the solver did |
| --- | --- |
| Calm, very low speed | The approximation supplied the loads through Reynolds 20,000 (1.106 m/s). The table started contributing just above it and supplied all loads at 21,000 (1.161 m/s). |
| Sideways flow at about 2.2 m/s | The table supplied all loads through 2.4° of sideslip in either direction, tapered between 2.4° and 3°, and contributed zero at and beyond the 3° edge tested. |
| Angle of attack at about 12 m/s | The solver accepted exactly −4° and +8°. It rejected −4.01° and +8.01° with an explicit table-range error. |

The reported edges describe the data and the solver's rules. A physical stall is a loss of lift as flow separates. The subsequent UIUC comparison documents measured peak lift for the SD7037 section. Problem 7 remains open for whole-aircraft stall behavior, and Problem 4 remains open for trainer hardware validation. [SD7037 stall evidence and demo handoff](trainer-sd7037-stall-evidence.md) · [Numerical results](trainer-airflow-envelope-audit.json) · [Airflow calibration notes](flight-motion-stage-1d-calibration.md)

## Reproduce

Run from the AeroLab root using the saved [SD7037 trainer inputs](trainer-sd7037-controlled-takeoff.md). Each report contains both time steps and the full recorded airflow series. The calm report also contains the isolated boundary probes.

```powershell
$trial = '../../work/trainer-sd7037-incidence-1deg'
$winds = @{ calm = '0'; right = '-0.1'; left = '0.1' }
foreach ($side in 'calm','right','left') {
  node scripts/verify-trainer-payload.mjs $trial "$trial/problem-7-airflow-$side.json" clearance aft-centerline $winds[$side] --airflow-audit
  if ($LASTEXITCODE -ne 0) { throw "Airflow replay failed for $side" }
}
```
