# Problem 7 · What real stall and recovery look like

## The wing’s angle can fall while the aircraft is still out of control

I replayed 19 power-on stall trials recorded by Princeton on an uncrewed Maule. Seven use the baseline aircraft. Twelve use small passive flaps on top of the wing. The recorded attitude and body rotation rates show how the aircraft moved. The researchers estimated angle of attack from pitch and the ground-relative flight path, so wind and gusts can shift that estimate. [Flight-test method, §3.3](https://doi.org/10.1073/pnas.2409268121) · [Published telemetry, CC BY 4.0](https://doi.org/10.5281/zenodo.13831092)

![Two Princeton flight records showing estimated angle of attack, filtered airspeed and bank through a roll departure and an observed return](assets/trainer-measured-stall-recovery.png)

| Trial | What the recordings show |
| --- | --- |
| Baseline, flight 1 trial 6 | The estimated angle peaked at **46.6°**. It fell to **−3.4°** just **0.40 s** later, while the aircraft was banked **97.6° left**, rolling at **136°/s** and flying at **7.80 m/s**. The clip ends with the bank still increasing. |
| Covert flaps, flight 2 trial 4 | The estimated angle peaked at **60.9°** and airspeed subsequently dipped to **6.73 m/s**. **3.50 s after the angle peak**, the aircraft was at **7.0°**, **9.62 m/s** and **0.16° left bank**. It held all return criteria for 0.55 s. The clip then ends shortly after the estimated angle passes below −4°. |

## How the replay checks for a return

After the highest estimated angle in the clip, the script checks for at least **0.50 s** with the angle between **−4° and +8°**, airspeed at least **90% of the first recorded value**, bank within **15°** of level and all three body rotation rates within **20°/s**. These thresholds define this offline benchmark. The angle range comes from the loaded SD7037 trainer’s existing table. The other thresholds check that the aircraft has regained speed and steadied its motion. The timestamps come from the nominal 20 Hz log, and the hold restarts after a gap over 0.10 s.

All 19 clips contain an estimated angle above +8°. Fourteen begin above it. One clip meets the return check. The other clips do not show a qualifying return during their recorded windows, so this count cannot measure recovery success. The published CSVs omit altitude, control inputs and the time of the pilot’s recovery command. The **3.50 s** is measured from the angle peak to the start of the observed window. The full representative PX4 log download returned HTTP 403 during this pass. [Representative flight in PX4 Flight Review](https://review.px4.io/plot_app?log=43b912d5-1cb7-4dd8-9b5e-2626d1618f0a)

## What this means for the AeroLab trainer

The measured departure gives the future trainer solver a concrete check. It must track how the aircraft banks and rotates, and whether it regains speed, even after the angle falls. The Maule results are specific to that airframe, setup and maneuver. The loaded 2.15 m SD7037 trainer still needs evidence for how quickly lift returns, how much control authority remains, and how much height recovery costs. **Problem 7 stays open for physical stall and recovery.** AeroLab’s supported angle range still ends at +8° in the modeled configuration. The saved gust benchmark reproduced its previous results at both integration steps. [Trainer solver checkpoint](trainer-stall-behavior.md)

## Reproduce

Pass the publisher’s ZIP directly, or pass its extracted `PaperRepo/FlightTestData` directory. Use Python with NumPy and Matplotlib. The [results JSON](trainer-measured-stall-recovery.json) records the source and each input CSV’s SHA-256 alongside the event samples.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/analyze-measured-stall-recovery.py 'C:/path/to/PNAS_2024-09268R_PaperRepo.zip' `
  docs/trainer-measured-stall-recovery.json --plot docs/assets/trainer-measured-stall-recovery.png
```
