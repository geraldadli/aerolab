# Problem 7 · Physical stall and recovery of the 2.15 m trainer

## What is measured today

UIUC measured lift and pitching moment on a clean SD7037 section while increasing and decreasing its angle. The measurements include the range where lift stops rising and the angle comes back down. Princeton recorded the motion of a complete small aircraft through stall, including a steep roll departure. AeroLab’s 2.15 m trainer is a digital design. There is no matching physical airframe or flight record in the project archive. [UIUC SD7037 test data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT) · [Princeton replay](trainer-measured-stall-recovery.md)

Kuzey and Tangöz also tested SD7037 wings at a comparable Reynolds number. Their test article was a 0.20 m by 0.20 m square wing with no tail. Its lift turned down between the 25° and 30° samples, depending on twist. The trainer has a tapered 2.15 m wing and a separate tail. The study shows how much the result can change with wing geometry and test setup. [Kuzey and Tangöz, Table 2 and Figure 5](https://doi.org/10.19113/sdufenbed.1701730)

## How the trainer calculation uses those measurements

At 12 m/s, with power off and no rotation or sideslip, AeroSandbox solves the airflow interaction between the main wing and the horizontal tail. The main wing uses the UIUC lift and pitching-moment curves for each strip’s local angle and Reynolds number. The solver runs both the increasing-angle and returning-angle measurements with the same geometry and balance point. It uses the modeled aerodynamic drag and tail loads, and adds the fin and fuselage separately. It withholds loads where the section equations fail to converge or any main-wing strip falls outside the measured grid. [Pinned AeroSandbox solver](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/nonlinear_lifting_line.py)

The angle at peak lift is an estimate for a steady, symmetric, fixed-speed snapshot with neutral elevator. At this speed the modeled peak lift exceeds twice the trainer’s 24.8 N loaded weight. A level-flight stall would require a separate speed and pitch-balance calculation at the corresponding Reynolds numbers. The lift and pitch can take different paths as angle rises and falls. The tunnel sweeps provide no clock for how fast the airflow reattaches. The elevator snapshots check the direction and strength of the initial pitch tendency. The roll response and full recovery trajectory remain unmeasured.

| Wing and tail panel resolution | Peak on the increasing-angle sweep | Pitch moment at that peak | Highest supported sample on the returning-angle sweep |
| --- | ---: | ---: | ---: |
| Four subdivisions per segment | **12.75°**, 63.76 N lift | −1.71 N·m | 12.50°, 63.99 N lift |
| Eight subdivisions per segment | **13.00°**, 63.24 N lift | −1.77 N·m | 11.75°, 60.97 N lift |

The increasing-angle sweep has a flat peak near **13°** on both resolutions. Both predict a nose-down moment there with the elevator neutral. The finer returning sweep has gaps, including just above its highest supported sample, so its turning point cannot be located reliably. The coarser increasing-angle model also predicted **−3.49 N·m** with the elevator at **+5°** at a **13.75°** aircraft angle. The finer model could not confirm the post-peak nose-down authority. Treat the coarse value as an isolated static result. [Full numerical results](trainer-measured-polar.json)

The power-off 1 g check solves for airspeed and elevator together. Both resolutions predict a minimum near 7.7 m/s and 12.8° when lift matches the loaded weight and the pitch moment is zero. [Power-off stall results](trainer-power-off-level-stall.md)

## Evidence needed for a physical value

| Question | Evidence to record on a matched aircraft |
| --- | --- |
| At what angle does lift stop increasing? | Whole-aircraft wind-tunnel lift and pitch while the angle rises and returns. Record the measured airspeed, angle, body and control positions, and power setting. A slow flight-test record also needs calibrated air-relative angle and normal acceleration to estimate where lift turns down. |
| Does the aircraft pitch down or drop a wing? | Synchronized attitude and roll, pitch and yaw rates through the break. Include actual elevator and aileron positions and power so an aircraft response can be distinguished from a control input. |
| How fast does it recover, and how much height does it lose? | The recovery command timestamp and a continuous record of angle, airspeed, attitude, rotation rates and height. Select a recovery window against the case’s stable reference flight before evaluating the run. Report the elapsed time to that window and the height lost from the command to the lowest point before the return. |

Match wing incidence and twist, tail and elevator geometry, surface finish, propeller, total mass and center of gravity before comparing numbers. The current modeled payload is 250 g on the centerline, 150 mm aft of the empty center of gravity. Retain the test conditions and the spread across repeated runs. The simulator’s +8° table limit serves as a supported calculation boundary.

## Reproduce

```powershell
$python = '../../work/aerosandbox-env/Scripts/python.exe'
& $python scripts/analyze-trainer-measured-polar.py '../../work/trainer-sd7037' `
  '../../work/trainer-sd7037-incidence-1deg' docs/trainer-measured-polar.json
```
