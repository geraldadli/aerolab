# Problem 7 · What drives the trainer’s nose near stall

## Why the steady models disagree

The starting point was the 2.15 m SD7037 trainer with the 250 g package aft on the centerline. The airplane is held at 12 m/s in calm air with the elevator neutral and the propeller off. I recovered each lifting surface’s force and pitch moment from the original numerical solutions. The contributions add up to the total pitch about the loaded center of gravity at both strip sizes. [Whole-aircraft comparison](trainer-whole-aircraft-stall.md)

| At 12° aircraft angle | AeroBuildup | Coupled linear LiftingLine |
| --- | ---: | ---: |
| Main wing | +2.70 N·m | +2.02 N·m |
| Horizontal tail | −6.01 N·m | −1.81 N·m |
| Whole aircraft | −2.89 N·m | +0.61 N·m |

Positive means nose-up. The tail produces the biggest difference. The coupled solver estimates that the wing changes the average incoming tail angle from **12° to 7.97°**. Applying that angle and speed to the AeroBuildup tail alone moves the total prediction from **−2.89 to −1.28 N·m**. The simulated pitch stays nose-down in that test. The remaining disagreement shows why changing just the tail inflow angle cannot reproduce the coupled solver. Linear LiftingLine uses a fixed local lift slope to solve circulation, which creates an additional approximation as the wing approaches maximum lift. [Pinned LiftingLine implementation](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py) · [Component results](trainer-tail-interaction.json)

The other AeroBuildup components sum to **+3.12 N·m** at this condition. With those loads held fixed, the tail after the downwash correction would have to fall from **4.40 N·m** to **3.12 N·m** nose-down before the total could change sign. That is about a **29% reduction** in the modeled tail moment. This calculation gives a target for measuring how strongly the separated wing wake affects the tail.

## What changes when the wing and tail are solved nonlinearly

I replaced the fixed-slope circulation calculation in the research comparison with AeroSandbox’s nonlinear section equations. A finer run including the fin as a coupled lifting surface encountered nonfinite values. For this symmetric pitch-only test, the nonlinear solve couples the main wing and horizontal tail, with independently calculated fin and fuselage loads added afterward. The solver starts from the linear circulation and checks the residual of every section equation. [Pinned nonlinear method](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/nonlinear_lifting_line.py)

| At 12 m/s and 12°, neutral elevator | Lift | Pitch about the loaded center of gravity |
| --- | ---: | ---: |
| Nonlinear, four subdivisions per wing segment | 65.81 N | −1.32 N·m |
| Nonlinear, eight subdivisions per wing segment | 65.19 N | −1.24 N·m |
| AeroBuildup with estimated wing flow applied to the tail | — | −1.28 N·m |

The nonlinear runs converged at both resolutions and agreed on **nose-down** pitch. Their direction and magnitude also agree with the separate downwash sensitivity test at this condition. This resolves the sign disagreement for the tested symmetric numerical comparison. Physical stall and recovery remain open because the separated airflow reaching the trainer’s tail and its time-dependent forces still need matched evidence. [Nonlinear probe results](trainer-nonlinear-pitch-probe.json) · [Wing–tail stall validation study](https://m-selig.ae.illinois.edu/pubs/AnandaSelig-2016-AIAA-Paper-2016-3541-GA-PostStallModeling.pdf)

## What the flight solver does at its limit

I used the loaded 3D flight model in a short offline power-off gust test. It starts at **12 m/s and 6°** with the elevator held at its initial pitch-balance setting. The gust builds smoothly from below. The free-flight state advances only after a complete supported integration step.

| Test | What happened at both time steps |
| --- | --- |
| 0.25 m/s gust, observe the rising gust through 0.080 s | Stayed within the angle and pitch-rate tables for that window |
| Same gust, request a longer run | Stopped at **0.139 s** when the nose’s turning rate exceeded the table range |
| 2.5 m/s gust | Stopped at **0.029 s** when the next evaluated angle reached about **8.02°**. The last accepted angle was **7.83°**. |

Both stops retain the last accepted state and record which input went outside its tabulated bounds. The diagnostic pulse is a controlled stress test. The short supported run checks model coverage during the gust rise. The scenario uses a fixed elevator, so it does not test recovery by the takeoff controller. [Transient results](trainer-stall-boundary.json)

Published small-aircraft recordings now provide two examples for the next comparison. One shows a roll departure while the angle falls. The other shows a brief return to low angle, near-level bank and recovered airspeed. [Measured stall and recovery benchmark](trainer-measured-stall-recovery.md)

The trainer calculation now uses the measured SD7037 rising and returning section curves directly. Its rising-angle lift peaks near 13° at a fixed 12 m/s. The finer calculation leaves gaps on the return and does not establish recovery. [Trainer-specific stall evidence](trainer-physical-stall-evidence.md)

## Reproduce

Run from the AeroLab root with the [same inputs used for the whole-aircraft study](trainer-whole-aircraft-stall.md).

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
$coordinates = '../../work/trainer-sd7037/sd7037.dat'
$trial = '../../work/trainer-sd7037-incidence-1deg'
& $python scripts/analyze-trainer-tail-interaction.py $coordinates $trial docs/trainer-tail-interaction.json
foreach ($mesh in 4,8) {
  & $python scripts/analyze-trainer-tail-interaction.py $coordinates $trial "$trial/nonlinear-longitudinal-$mesh.json" --nonlinear-mesh $mesh
}
node scripts/verify-trainer-stall-boundary.mjs $trial docs/trainer-stall-boundary.json
```
