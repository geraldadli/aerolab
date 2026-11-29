# Problem 7 · How circulation response time changes recovery

This power-off test starts at the same balanced **12.8°** state in both wing resolutions. It uses the same 250 g aft-centerline payload, elevator command, **0.10 m²/s** circulation-change limit, and **0.50 s** recovery hold. The study tests half and twice the previous circulation response time at **10, 5, and 2.5 ms**. The one-chord column uses the archived results. [One-chord baseline](trainer-recovery-circulation-memory.md)

At the reference chord and starting speed, the three responses are approximately **17, 34, and 68 ms**. Each response scales with local chord and current airspeed during the run. Recovery time is measured from the recovery command. Height loss is measured from the starting height through the end of the hold.

## Recovery time and height loss

All **12 new runs** passed the old **11.46°** stop and completed the recovery hold. The largest circulation change was **0.01454 m²/s** at four subdivisions, half response time, and a 10 ms step. All accepted steps passed the circulation, load-equation, elevator-rate and power-off energy checks.

| Subdivisions | Time step | Half response | Current response | Double response |
| --- | ---: | ---: | ---: | ---: |
| 4 | 10 ms | 1.8400 s / 1.966 m | 1.8500 s / 1.973 m | 1.8700 s / 1.989 m |
| 4 | 5 ms | 1.8350 s / 1.955 m | 1.8450 s / 1.963 m | 1.8650 s / 1.978 m |
| 4 | 2.5 ms | 1.8325 s / 1.950 m | 1.8425 s / 1.958 m | 1.8650 s / 1.978 m |
| 8 | 10 ms | 1.8800 s / 2.042 m | 1.8900 s / 2.051 m | 1.9100 s / 2.068 m |
| 8 | 5 ms | 1.8800 s / 2.042 m | 1.8900 s / 2.050 m | 1.9100 s / 2.068 m |
| 8 | 2.5 ms | 1.8800 s / 2.042 m | 1.8875 s / 2.045 m | 1.9075 s / 2.062 m |

At matched resolutions and time steps, the double response took **0.0275–0.0325 s** longer and lost **0.021–0.028 m** more than the half response. The panel resolution had a larger effect in this test. At matched response times and time steps, the finer model took **0.040–0.048 s** longer and lost **0.076–0.091 m** more. [Numerical results and verified limits](trainer-recovery-response-time-sensitivity.json)

![Recovery time and height loss at half, current, and double response time, for both panel resolutions](assets/trainer-recovery-response-time-sensitivity.png)

**Problem 7 remains open.** The sampled response times all carry this shallow, symmetric maneuver through the numerical stop. The response time still needs trainer-specific measurements, along with the physical stall break and recovery height loss.

## Reproduce

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
$source = '../../work/trainer-sd7037'
$replays = '../../work/trainer-sd7037-incidence-1deg'
foreach ($response in '0.5','2') {
  & $python scripts/verify-trainer-stall-recovery.py $source $replays `
    "$source/recovery-response-$response.json" --circulation-memory-chords $response
  if ($LASTEXITCODE -ne 0) { throw "Response-time run failed for $response chord transit times" }
}
```
