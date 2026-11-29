# Problem 7 · Whole-aircraft stall investigation

The complete trainer can respond differently from an isolated wing. A larger aircraft angle changes lift across the wing, and the air reaching the tail determines how the nose pitches. This study measures the disagreement between two numerical methods before using either one beyond the flight table.

## What we tested

1. **Start with the verified aircraft.** Use the SD7037 main wing, the horizontal and vertical tail, the fuselage, and the balance point with the 250 g payload 150 mm aft on the centerline. Recompute three archived flight-table points before investigating higher angles. The largest difference was below `5 × 10⁻¹³` in the six aerodynamic coefficients.
2. **Hold the airflow steady.** At 11, 12, and 16 m/s in calm air, calculate lift and pitching moment from −4° to +24°, in 0.25° steps. These are fixed conditions with power off, zero body rates, and no ground or propeller effects. The steady calculation is separate from the departure replay. [Pinned AeroBuildup source](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/aero_buildup.py)
3. **Find where the elevator can balance pitch.** Scan the elevator from −12° to +5° at every aircraft angle, then refine each sampled sign change in pitch moment. Zero pitch moment means the aerodynamic forces cancel their nose-up and nose-down effects at that snapshot. A negative pitch slope with the elevator held means a small increase in angle tends to pitch the nose back down. Speed control and recovery require a flight-dynamics check.
4. **Compare a second method near the wing reference.** At 12 m/s with neutral elevator, run the same whole aircraft with LiftingLine, which couples the lifting surfaces through their induced airflow. Repeat at two strip resolutions. The two methods also differ in their approximations for section and finite-wing loads, so this comparison does not isolate the tail wake. [Pinned LiftingLine source](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py)

## What the models say

| Airspeed | AeroBuildup peak lift with neutral elevator | AeroBuildup peak lift with pitch balanced |
| ---: | ---: | ---: |
| 11 m/s | 14.00° aircraft angle | 13.75° |
| 12 m/s | 14.00° | 13.75° |
| 16 m/s | 14.25° | 13.75° |

At **12 m/s** and **12° aircraft angle**, the earlier wing-only study had just crossed its section lift reference. AeroBuildup still predicts rising total lift. It assigns about **+2.70 N·m** of nose-up pitch to the main wing and **−6.01 N·m** of nose-down pitch to the horizontal tail at neutral elevator. It finds pitch balance at about **−8.65° elevator**. [Earlier wing study](trainer-sd7037-wing-envelope.md)

| Whole-aircraft model at 12 m/s and 12°, neutral elevator | Lift | Pitch moment |
| --- | ---: | ---: |
| AeroBuildup | 69.52 N | −2.89 N·m, nose-down |
| LiftingLine, finer strip resolution | 51.55 N | +0.61 N·m, nose-up |

Both LiftingLine strip resolutions predict nose-up pitch at this condition. Changing resolution moves its lift by about **0.19 N** and pitch moment by **0.04 N·m**. The difference between methods is much larger. The balance point in AeroBuildup therefore gives an estimate for that method. The direction the real trainer's nose would move remains unresolved. Published wing–tail stall studies use coupled flow models checked against whole-aircraft measurements. [Ananda and Selig’s wing–tail study](https://m-selig.ae.illinois.edu/pubs/AnandaSelig-2016-AIAA-Paper-2016-3541-GA-PostStallModeling.pdf) · [Full results](trainer-whole-aircraft-stall.json)

## What to show in the demo

![Predicted whole-aircraft lift and pitch about the loaded balance point at 12 metres per second](assets/trainer-whole-aircraft-stall.png)

Start at the orange **+8° flight-table edge**. Move to the blue strip at **11.5°–12.0°** from the wing-only check. At 12°, compare the solid line and the diamond on the pitch plot. They sit on opposite sides of zero, so the research models give opposite directions for the nose. The simulator retains its supported **−4° to +8°** range. Problem 7 remains open for measured stall onset, tail-flow behavior, and recovery of the full trainer.

The [stall-behavior follow-up](trainer-stall-behavior.md) breaks down the nose-up and nose-down predictions and checks the simulator’s response when a gust pushes a state past its table limits.

## Reproduce

Run from the AeroLab root after reproducing the [wing study](trainer-sd7037-wing-envelope.md).

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
$coordinates = '../../work/trainer-sd7037/sd7037.dat'
$trial = '../../work/trainer-sd7037-incidence-1deg'
& $python scripts/analyze-trainer-whole-aircraft-stall.py $coordinates $trial docs/trainer-whole-aircraft-stall.json docs/assets/trainer-whole-aircraft-stall.png
```
