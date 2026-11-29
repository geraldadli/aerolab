# Problem 5 · Why SD7037 unloads the wheels early

The SD7037 wing builds enough lift to unload both main wheels **before the 11 m/s rotation command**. This happened in calm air and both 0.10 m/s crosswinds at both time steps. The model is the same 450 W, 2.15 m trainer from the airfoil trial. [Original airfoil trial](trainer-sd7037-airfoil-trial.md)

## What happens before the command

| Calm run near 10.95 m/s | Original NACA 2412 | SD7037 |
| --- | ---: | ---: |
| Nose pitch | 0.107° | 0.265° |
| Upward aerodynamic force | 19.03 N | 23.06 N |
| Upward part of propeller thrust | 0.030 N | 0.075 N |
| Left / right main-wheel load | 1.69 / 1.70 N | 0 / 0 N |
| Aircraft weight | 22.37 N | 22.37 N |

At 2.060 s the SD7037 tires still had about 0.06 mm of modeled compression, but their spring and damping forces had already fallen to zero. The wheel-contact solver placed physical separation of the main wheels between 2.065 and 2.066 s across the six cases. At 2.070 s, when the outer controller next checked the state, it recorded about 11.015 m/s and stopped the run. An earlier check within the 10 ms controller interval cannot restore wheel load that has already fallen to zero below the trigger.

## Controlled rotation check

Elevator and throttle adjustments with the original gear did not keep both main wheels loaded through a complete rotation. A shorter modeled nose strut gave the aircraft a slightly nose-down stance. A representative setup used a **3.5 mm shorter nose strut**, a **1° nose-down elevator command** during the ground roll, and reduced power at the rotation transition. Its nose-up assist faded as the pitch rate approached the aerodynamic model's limit. The controller still checked the **11 m/s trigger every 10 ms**.

| Wind | Ground step (ms) | Lightest main wheel at command (N) | Highest pitch with a loaded main wheel and nose wheel clear |
| --- | ---: | ---: | ---: |
| Calm | 0.50 | 0.396 | 0.129° |
| Calm | 0.25 | 0.396 | 0.132° |
| From right | 0.50 | 0.398 | 0.134° |
| From right | 0.25 | 0.398 | 0.134° |
| From left | 0.50 | 0.395 | 0.129° |
| From left | 0.25 | 0.395 | 0.132° |

All three wheels were loaded when the rotation command was issued in all six runs. Separation came later at about 19.41 m. The contact substeps confirmed that the main wheels lost their load before the nose reached **0.25°**. A further calm-air power reduction raised the supported pitch to **0.180°**, still below the check. The six verification runs stopped before sustained climb. The **0.05 m** clearance-distance tolerance still applies once both time steps produce a 15 m event. The air steps paired with the table are 2.50 and 1.25 ms. [Forces and replay results](trainer-sd7037-rotation-check.json)

## Reproduce the audit

Use the archived original and regenerated SD7037 tables from the [airfoil trial](trainer-sd7037-airfoil-trial.md). Run from the AeroLab root.

```powershell
$original = '../../work/trainer-span-search'
$trial = '../../work/trainer-sd7037'
node scripts/verify-trainer-sd7037-takeoff.mjs $original $trial "$trial/unloading-audit.json" audit
node scripts/verify-trainer-sd7037-takeoff.mjs $original $trial "$trial/rotation-check.json" verify '1,0.18,3.5,0.04,5,-1' --contact-rotation
node scripts/verify-trainer-sd7037-takeoff.mjs $original $trial "$trial/low-power-screen.json" screen '1,0.1,3.5,0.01,5,-1' --contact-rotation
```
