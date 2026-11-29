# Problem 7 · Power-off stall check at the loaded weight

The 2.15 m SD7037 trainer carries the 250 g payload 150 mm aft of the empty center of gravity on the centerline. The archived loaded mass is **2.531 kg**, giving a weight of **24.82 N**. This check uses calm air at **1.225 kg/m³**, zero thrust, zero rotation and a horizontal flight path. With power off and no descent, drag slows the aircraft. Each balance point describes a moment during that slowdown.

The solver increases aircraft angle in 0.25° steps. At each angle it solves for the airspeed that makes **lift equal weight** and the elevator angle that makes the **pitch moment zero** about the loaded center of gravity. It also solves the wing and tail airflow together. The main wing uses the increasing-angle SD7037 tunnel curves at each strip’s local Reynolds number. Supported points must satisfy both the measured section grid and the existing elevator range of −12° to +5°. [UIUC section data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT) · [Trainer measured-polar method](trainer-physical-stall-evidence.md)

## Lowest balanced speed

| Panel resolution | Airspeed | Aircraft angle of attack | Elevator angle | Lift | Pitch moment |
| --- | ---: | ---: | ---: | ---: | ---: |
| Four subdivisions per segment | **7.718 m/s** | **12.758°** | −6.488° | 24.824 N | ≈ 0 N·m |
| Eight subdivisions per segment | **7.746 m/s** | **12.779°** | −6.355° | 24.824 N | ≈ 0 N·m |

Both resolutions place the speed minimum inside the same **12.50°–13.00°** bracket. Each endpoint needs a slightly higher speed to carry the same weight with pitch balanced. The finer resolution raises the minimum by **0.027 m/s** and shifts the angle by **0.021°**. At both minima the elevator is within range, and the main-wing sections are inside the measured lift and moment grid. The difference between resolutions measures sensitivity to strip size. [Full solver results](trainer-power-off-level-stall.json)

## What remains open

The finer calculation first loses trim convergence at **14.00°**, and the coarser calculation at **14.25°**. Both losses occur beyond the bracketed minima. The result is an offline estimate for the steadily increasing-angle branch. The hosted departure solver’s supported angle range ends at **+8°**. **Problem 7 remains open** for the physical stall break, the behavior after it, and the time and height needed to recover.

A follow-up traced the static solution paths from 12.8° and found a separate fine-resolution path that passes 14°. [Static trim convergence investigation](trainer-trim-convergence.md)

## Reproduce

Run from the AeroLab root with the archived geometry, payload case and tunnel data.

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/analyze-trainer-level-stall.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-power-off-level-stall.json
```
