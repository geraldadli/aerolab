# Trainer ground effect

Problem 4b now includes a separate aerodynamic ground-effect model for the **2.15 m trainer**. The comparison uses a calm, level runway and the same wheel rolling coefficient of **0.035**. As the wing gains lift, it can take weight off the wheels, which still affects the force they generate. [Runway resistance study](trainer-runway-sensitivity.json)

## What happens close to the runway

Ground effect reduces the downward flow behind the wing. At the same airspeed and angle, the modeled wing makes more lift and uses less drag to generate that lift. At a wing height of **0.22 m**, about one-tenth of the span, the model estimates **9% more main-wing lift** and **35% less drag from making lift**. Those percentages apply to the wing at a fixed angle. During a takeoff the controller changes the angle and power as the aircraft climbs. [NASA wind-tunnel comparison](https://ntrs.nasa.gov/citations/19700009363)

| Calm takeoff | Free-air model | With ground effect |
| --- | ---: | ---: |
| Estimated distance when last wheel leaves the runway | 10.68 m | 9.89 m |
| Distance to whole-aircraft 15 m clearance | 158.03 m | 156.86 m |

At the first recorded liftoff sample, the ground-effect correction adds **1.41 N** of lift and cuts **0.08 N** of drag. The wing is **0.25 m** above the runway at that sample. Both runs passed the runway and obstacle checks with the same actuator limits. Halving the integration steps changed the ground-effect clearance distance by **less than 0.01 mm**, within the existing **0.05 m** limit. The no-effect case reproduced the archived calm liftoff and clearance distances exactly. [Full run verification](trainer-ground-effect-verification.json)

## What the model represents

The solver uses the winning trainer's main-wing span and chord profile, with a linear lift fit for its NACA 2412 section from pinned AeroSandbox 4.2.10. It mirrors the wing's trailing vortices below a flat runway so the ground reduces their downward influence. The correction adds only the difference between the isolated wing near the ground and the same isolated wing in free air, leaving the rest of the aircraft's load calculation separate. It uses the height of the wing's quarter-chord reference point as the aircraft pitches. The wake calculation treats the wing as flat. The result fades to exactly free air by two spans. [Image-wake method](https://web.mit.edu/drela/Public/web/aswing/ASWING_Extended_User_Manual.pdf) · [Ground-effect coefficients and geometry](../simulation/data/trainer-ground-effect-v1.json)

The generator checked 80 versus 160 strips and reproduced the analytical free-air result for an elliptical wing to within **0.36%** for lift and induced drag. A separate limit check recovered the section lift slope with zero induced drag at zero height and the free-air result far from the ground. The runway run is an offline simulation of the trainer. The tail and propwash follow-up adds both effects and records the takeoff failures they exposed. The aerodynamic comparison uses an ideal, flat runway and still needs trainer-specific measurements. [Tail and propwash checkpoint](trainer-installation-checkpoint.md)

## Reproduce

All **234 regression tests** passed.

Run from the AeroLab root with the archived trainer search tables. The coefficient generator uses the pinned AeroSandbox Python environment.

```powershell
python simulation/generate_trainer_ground_effect.py simulation/data/trainer-ground-effect-v1.json
node scripts/verify-trainer-ground-effect.mjs ../../work/trainer-span-search
node --test tests/trainer-ground-effect.test.mjs
```
