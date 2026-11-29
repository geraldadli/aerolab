# Problem 7 · From airfoil measurements to the trainer wing

The wind tunnel measured a section of SD7037. The trainer has a full wing, with a wider root, a narrower tip, and its own airflow. This study asks which part of that wing comes closest to the measured section's lift peak as the aircraft angle increases.

## How the check works

1. **Start with the same wing.** Load the saved 2.15 m trainer geometry with its 1° mounting angle and the same SD7037 coordinates. Use recorded airspeed, angle of attack and sideslip for the departure snapshots.
2. **Calculate what each section sees.** Cut the wing into narrow strips. AeroSandbox calculates how the wing turns the airflow. That changes the angle each strip sees, usually reducing it compared with the angle set by the aircraft and wing mount alone. [Pinned AeroSandbox lifting-line source](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py)
3. **Compare with a measured reference.** Match each strip's Reynolds number, which depends on its chord and airspeed, to the clean UIUC tests. Between tests, interpolate the earliest angle at which the measured lift reached its maximum. Withhold the comparison outside the measured Reynolds range. [UIUC SD7037 tunnel data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT)

The plotted gap is the section peak reference minus the calculated local angle. A positive value means that strip is below the reference. Zero marks a screen for further investigation. The wing-only calculation uses steady airflow, neutral ailerons and zero body rates. It leaves out the fuselage and tail, propeller flow, ground effect, and the unsteady airflow that develops during a real stall.

## What the results say

| Condition | Aircraft angle | Local angle at the closest covered strip | Gap to section peak |
| --- | ---: | ---: | ---: |
| Highest-angle departure snapshots, closest case across both steps and three winds | 1.44° | 1.55° | 9.33° below |
| Flight table's angle edge at 12 m/s | 8.00° | 7.30° | 3.58° below |
| Offline probe at 12 m/s | 11.50° | 10.70° | 0.18° below |
| Offline probe at 12 m/s | 12.00° | 11.22° | 0.34° above |

At **12 m/s** the closest section reached the interpolated tunnel reference between **11.5° and 12.0° of aircraft angle**, around **0.41 m from the centerline**. All three strip resolutions agreed on that bracket. At the tested angles near the bracket and the table edge, the largest change in the calculated gap across resolutions was about **0.03°**. This comparison checks the numerical effect of strip size. Whole-aircraft stall still needs evidence on the finite wing and aircraft.

The highest-angle departure snapshot from each of the six accepted replays had tunnel coverage across all 128 strips. At the fastest climb snapshots, around **15.96 m/s**, only **80 of 128** strips had a comparable tunnel test range. The wider inboard strips went above **296,000**, the highest Reynolds number in the clean tests used here, so their gap was withheld. The verification replays still use the **11 m/s** rotation trigger and **0.05 m** clearance-distance tolerance. [Numerical results](trainer-sd7037-wing-envelope.json) · [Departure verification](trainer-sd7037-stall-evidence.md)

## How to demonstrate it

![Two charts showing local wing angle by span and the gap to the clean SD7037 section peak as aircraft angle increases](assets/sd7037-wing-envelope.png)

1. **Start at liftoff.** The blue line shows what the calm-air wing sections saw near liftoff. The wide gap to the dashed reference shows how far those sections were from the measured section peak in this reconstruction.
2. **Point to +8° on the right.** This is the last supported aircraft angle on that side of the departure model's table. At the closest strip, the mounting angle and geometry put the strip at 8.99° before downwash. The wing's downward deflection of the air subtracts 1.69°, leaving 7.30° locally. That is 3.58° below the section reference.
3. **Follow the amber area.** The offline sweep reaches the section peak reference between 11.5° and 12.0°. Use the crossing to show where more evidence is needed before simulating a stall. Problem 7 remains open for the wing and aircraft response beyond the current table.

The [whole-aircraft follow-up](trainer-whole-aircraft-stall.md) checks how the tail and fuselage change lift and pitch near this crossing. The [inboard coverage study](trainer-sd7037-inboard-coverage.md) uses a separate higher-Reynolds tunnel test to compare the 48 strips omitted at the fastest climb condition.

## Reproduce

Run from the AeroLab root with the same archived geometry, UIUC file and departure replays as the [section evidence report](trainer-sd7037-stall-evidence.md).

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
$sources = '../../work/trainer-sd7037'
$replays = '../../work/trainer-sd7037-incidence-1deg'
& $python scripts/analyze-sd7037-wing-envelope.py $sources $replays docs/trainer-sd7037-wing-envelope.json docs/assets/sd7037-wing-envelope.png
```
