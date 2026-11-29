# Problem 5 · SD7037 on the 2.15 m trainer

**The SD7037 trainer separated from the runway before the rotation command in all six runs.** At 2.060 s it was still on its ground roll at about 10.950 m/s. By the next controller update at 2.070 s, it was at about 11.015 m/s and all three wheels had separated. The 11 m/s trigger and 10 ms controller update interval were the same for both profiles.

The trial replaces NACA 2412 with SD7037 at all three main-wing stations of the 2.15 m span, 87.5% chord design. It uses the same 0.565 m² wing planform, 2.281 kg modeled aircraft mass, center of gravity, inertia, tail, gear, 450 W propulsion and controller as the offline ranking. The atmosphere is sea-level, the runway is level, and crosswinds are 0.10 m/s from the named side. [Original trainer study](trainer-climb-limit-fix.md) · [AeroSandbox source](https://github.com/peterdsharpe/AeroSandbox) · [SD7037 coordinates](https://m-selig.ae.illinois.edu/ads/coord/sd7037.dat)

## Distance and energy

| Wind | Ground / air step (ms) | NACA 2412 liftoff (m) | NACA 2412 to 15 m (m) | NACA 2412 energy to 15 m (Wh) | SD7037 early separation (m) | SD7037 energy to stop (Wh) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Calm | 0.50 / 2.50 | 10.70975 | 158.02608 | 0.543578 | 9.22873 | 0.157458 |
| Calm | 0.25 / 1.25 | 10.70975 | 158.02602 | 0.543580 | 9.22873 | 0.157458 |
| From right | 0.50 / 2.50 | 10.70853 | 158.02178 | 0.543579 | 9.22708 | 0.157458 |
| From right | 0.25 / 1.25 | 10.70853 | 158.02162 | 0.543583 | 9.22708 | 0.157458 |
| From left | 0.50 / 2.50 | 10.70842 | 158.02126 | 0.543591 | 9.22698 | 0.157458 |
| From left | 0.25 / 1.25 | 10.70842 | 158.02126 | 0.543591 | 9.22698 | 0.157458 |

The distances are down the runway from the start. Liftoff is the first recorded all-wheel separation in an accepted departure. The SD7037 distance is the position when the guard detected early separation and stopped the run. Its energy covers only that partial run.

The NACA 2412 aircraft passed the finite obstacle and reached the 15 m plane with the lowest part of the aircraft above it in all six runs. Its biggest clearance-distance change between step sizes was **0.164 mm**, below the **50 mm limit**. For SD7037 the 15 m event, its distance and its energy are unavailable, so it earned no clearance pass. [Raw solver results](trainer-sd7037-airfoil-trial.json)

## Model checks

- AeroSandbox 4.2.10 and NeuralFoil 0.3.3 rebuilt the higher- and lower-speed forces and moments. All 320 independent comparison points passed the existing coefficient tolerances against direct AeroSandbox calculations.
- At 11 m/s in a matched calculation at zero body angle of attack and neutral controls, the upward aerodynamic force increased from about 18.8 N to 22.3 N. The modeled aircraft weighs 22.37 N. This helps explain the earlier unloading of the wheels.
- The SD7037 wing mesh fit inside the existing full-aircraft clearance envelope over 33 sampled aileron settings, with at least 23.3 mm of room to the wing box faces. The remaining envelope components use the original geometry.
- The model keeps the existing approximate airflow below the supported coefficient tables and the original assumed mass and structure. These are simulation results. Hardware validation remains open in Problem 4.

## Reproduce

Use the pinned AeroSandbox environment from the [original span and chord study](trainer-span-chord-search.md). Run from the AeroLab root.

```powershell
$trial = '../../work/trainer-sd7037'
New-Item -ItemType Directory -Path $trial -Force | Out-Null
Invoke-WebRequest 'https://virtual-aerospace-lab-f22bb.web.app/airfoil-data/v1/sources/geometry/sd7037.dat' -OutFile "$trial/sd7037.dat"
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python simulation/generate_trainer_airfoil_trial.py "$trial/sd7037.dat" $trial
node scripts/verify-trainer-airfoil-trial.mjs '../../work/trainer-span-search' $trial "$trial/replayed-airfoil-trial.json"
& $python scripts/verify-trainer-airfoil-envelope.py "$trial/sd7037.dat" "$trial/replayed-airfoil-trial.json" "$trial/envelope-check.json"
```
