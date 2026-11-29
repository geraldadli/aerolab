# Problem 5 · Verifying SD7037 takeoff with a lower wing mounting angle

The earlier SD7037 setup could reach the **11 m/s rotation command** on its wheels. The main wheels then unloaded before the nose reached **0.25°**. This trial reduces the modeled main-wing mounting angle from **2° to 1°** and returns to the original 450 W ranking setup's gear and controller. [Wheel unloading diagnosis](trainer-sd7037-wheel-unloading.md)

## Select the wing angle

I calculated whole-aircraft aerodynamic forces at 11 m/s for six wing mounting angles, three body angles, and three elevator positions. The table shows the level-flight-path snapshot at the **0.25° rotation checkpoint** with neutral elevator. The difference between weight and upward aerodynamic force estimates the load available for the wheels. Individual wheel loads also depend on thrust, pitch moment and motion.

| Wing mounting angle | Upward aerodynamic force | Weight minus upward aerodynamic force |
| ---: | ---: | ---: |
| 2.00° | 23.39 N | −1.02 N |
| 1.75° | 22.57 N | −0.20 N |
| 1.50° | 21.73 N | 0.64 N |
| 1.25° | 20.88 N | 1.50 N |
| **1.00°** | **19.99 N** | **2.38 N** |
| 0.75° | 19.07 N | 3.30 N |

I selected **1°** because the zero-body-angle comparison closely matches the original NACA 2412 trainer's force at that speed, while leaving a 2.38 N difference at 0.25°. The time-domain replay checks the actual order of wheel unloading, rotation and liftoff. [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox)

## Calm-air controlled takeoff

Both rebuilt tables passed all **320** held-out coefficient checks under the existing tolerances. The wing stayed inside the declared clearance envelope at all 33 sampled aileron settings, with at least 23.5 mm of space to the wing box faces. The very-low-speed fallback also uses the new mounting angle.

With the original controller, the lightest main wheel still carried 1.55 N at the rotation command. The aircraft separated near 10.96 m without recording the required nose-up rotation while a main wheel was loaded. I then ramped throttle toward 65% between 5 and 10.5 m/s, requested 35% through rotation, and added up to 0.75° of nose-up elevator during rotation. This assist fades before the modeled pitch-rate limit. The aircraft retains its original gear, 450 W motor rating, 10 ms controller update and **11 m/s trigger**.

| Calm-air check | 0.50 ms ground step | 0.25 ms ground step |
| --- | ---: | ---: |
| Airspeed when rotation was commanded | 11.02449 m/s | 11.02449 m/s |
| Lightest main wheel at command | 1.526 N | 1.526 N |
| Pitch at established rotation | 0.252° | 0.252° |
| Lightest main wheel at established rotation | 1.672 N | 1.672 N |
| Liftoff distance | 12.35413 m | 12.35413 m |

The nose wheel was clear before the main wheels separated. The trainer then met the existing first-liftoff checkpoint, including sustained separation, positive climb and 0.5 m center-of-gravity height.

## Crosswinds and 15 m clearance

The selected setup passed controlled takeoff, sustained climb, the finite obstacle, and whole-aircraft 15 m clearance in calm air and both 0.10 m/s crosswinds. Each wind ran with 0.50 / 2.50 ms ground and air steps, then with 0.25 / 1.25 ms steps. The table shows standard-step distances and the absolute difference between steps.

| Wind | Liftoff distance | Distance to 15 m | Energy to 15 m | Clearance-distance difference |
| --- | ---: | ---: | ---: | ---: |
| Calm | 12.354 m | 154.30463 m | 0.53322 Wh | 0.0273 mm |
| From right | 12.353 m | 154.30024 m | 0.53322 Wh | 0.0060 mm |
| From left | 12.352 m | 154.30039 m | 0.53321 Wh | 0.0156 mm |

All three refinement checks passed the existing **0.05 m** clearance-distance tolerance. The lowest main-wheel load at the command was 1.522 N across the six runs. The minimum geometric margin over the finite obstacle was 1.067 m.

Compared with the original 2.15 m NACA 2412 trainer setup, this SD7037 configuration lifted off about **1.64 m farther down the runway**, reached whole-aircraft 15 m clearance about **3.72 m sooner** and used about **0.0104 Wh less** to reach it. The comparison includes the wing angle and controller changes. The calm-air throttle-only setup also passed all gates at both steps and reached 15 m at 158.92 m. [Full solver results and provenance](trainer-sd7037-controlled-takeoff.json) · [Original trainer checkpoint](trainer-climb-limit-fix.md)

## Reproduce

Use the pinned AeroSandbox environment and the same SD7037 coordinates as the [airfoil trial](trainer-sd7037-airfoil-trial.md).

```powershell
$coordinates = '../../work/trainer-sd7037/sd7037.dat'
$trial = '../../work/trainer-sd7037-incidence-1deg'
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python simulation/generate_trainer_sd7037_incidence.py $coordinates '../../work/trainer-sd7037/incidence-force-screen.json'
& $python simulation/generate_trainer_sd7037_incidence.py $coordinates $trial --delta-deg -1
node scripts/verify-trainer-sd7037-incidence.mjs $trial "$trial/calm-takeoff.json" takeoff
node scripts/verify-trainer-sd7037-incidence.mjs $trial "$trial/calm-assist.json" takeoff 0 '0.65,0.35,-0.75'
node scripts/verify-trainer-sd7037-incidence.mjs $trial "$trial/clearance-all.json" clearance all '0.65,0.35,-0.75'
```
