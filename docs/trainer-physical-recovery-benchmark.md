# Problem 7 · First comparison with recorded stall recovery

The trainer’s finest simulation gives **1.8825 s** to confirm recovery and **2.071 m** of height loss. The first physical benchmark uses published recordings from a 26%-scale Sport Cub and a flight trace from a Great Planes Avistar Elite. Both are small aircraft with a separate tail. Their airframes, stall entries, and control inputs differ from AeroLab’s 2.15 m SD7037 trainer. [Trainer calculation](trainer-recovery-spanwise-stability.md) · [Sport Cub flight-test paper](https://doi.org/10.2514/6.2019-1616) · [Avistar flight-test paper](https://doi.org/10.2514/6.2020-0780)

## Sport Cub flight recordings

I analyzed all seven no-flap stall clips in the UAV Database MATLAB archive. I timed each clip from the first sustained return of the logged elevator to within **1°** of its late-clip position after the largest elevator excursion. That is a timestamp recoverable from the log. The AeroLab simulation starts its clock at the controller’s recovery command.

For a recorded return I looked for **0.50 s** with the estimated airflow angle between **−4° and +8°**, pitch rate within **12°/s**, bank within **15°**, and roll and yaw rates within **20°/s**. The speed floor was **90%** of the median pitot airspeed in the clip’s first half-second. I measured GPS height lost from the elevator return to the lowest point through confirmation. Scoring ends at the next distinct elevator excursion or the end of the clip. [Source archive and attribution](https://uavdb.org/cub-download.php) · [All seven scored clips](trainer-sport-cub-recovery-benchmark.json)

| Clip, by archive time range | Time from logged elevator return | GPS height lost through confirmation |
| --- | ---: | ---: |
| 418, 474–498 | 5.9 s | 15.9 m |
| 418, 856–864 | 5.4 s | 11.6 m |
| 420, 642–654 | 5.4 s | 18.5 m |
| 420, 709–730 | 11.5 s | 33.8 m |
| Three other clips | Window unobserved during the clip | — |

All seven clips show a nose-down pitch rate after the elevator return. The propeller was still turning at roughly **2,500–3,840 RPM** when the logged motor current was near zero. The report keeps that propulsion state visible because it can affect airflow over the wing and tail. The count of four observed returns describes these selected recordings.

The archive computes angle of attack from GPS ground velocity rotated into the aircraft’s frame. Wind can shift that estimate. The GPS angle and altitude update roughly every **0.23 s** in these clips. The replay interpolates between supported observations on a 0.02 s grid and skips GPS gaps above 0.30 s. Adding or subtracting **2°** is a sensitivity check, with the offset chosen for this replay. It leaves two confirmations unchanged, moves another by about half a second, and moves the 11.5 s result to 6.3 s under the −2° offset. That last timing is especially sensitive to how airflow angle is measured.

## Avistar RC trainer

In the published **+250 g** Avistar trial, the elevator trace returns around **5.9 s**. I extracted the vector altitude and elevator traces from Figure 20 and calibrated them to the printed axis ticks. By the end of the plot, at **8.35 s**, the Avistar had lost about **20 m** and was still pitched about **38° nose down**. The plot gives a partial height loss through the recorded interval. The archive’s Avistar download page currently lists the raw data as forthcoming. [Avistar Figure 20](https://cs-people.bu.edu/rmancuso/files/papers/UAVDB_Avistar_AIAAScitech20.pdf#page=23) · [Avistar data page](https://uavdb.org/avistar-download.php)

## What this pass establishes

The simulated trainer predicts an initial nose-down response, which is also visible in the Sport Cub recordings. The flight records show why a drop in airflow angle alone is insufficient. Airspeed and rotation also have to settle, and the point from which time and height are measured matters. The recorded values describe those aircraft and maneuvers. The simulated **1.88 s** and **2.07 m** still need a comparable record from a flight article matching the trainer’s geometry, loading, and propeller state.

**Problem 7 stays open.** For a matched comparison, the record needs a synchronized recovery command, elevator position, calibrated air-relative angle and airspeed, roll/pitch/yaw rates, altitude, and propeller speed. The measured record should cover the entire recovery hold and retain repeat-to-repeat variation. [Trainer physical evidence and measurement requirements](trainer-physical-stall-evidence.md)

The matched-flight intake describes the required log channels and how to score a recording once it is available. [Matched recording intake](trainer-recovery-recording-intake.md)

## Reproduce the Sport Cub replay

Download the MATLAB maneuver bundle from the UAV Database and pass the ZIP to the replay script. The JSON records the archive and individual clip SHA-256 hashes.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/analyze-sport-cub-recovery.py 'C:/path/to/Cub_flight_data_mat.zip' `
  docs/trainer-sport-cub-recovery-benchmark.json
```
