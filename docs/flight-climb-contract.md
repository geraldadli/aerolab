# Calm climb and clearance contract

17 November 2026. This extends the [first-liftoff contract](flight-takeoff-contract.md) without changing its default run or the public planar simulator.

## What counts as success

1. Complete the existing acceleration, rotation and 0.5 m CG-height checkpoint. Continue its exact physical state, achieved controls and battery draw.
2. Sustain at least three seconds of upward motion: vertical speed at least 0.5 m/s, airspeed 13–17 m/s, flight-path angle 4–8°. Guidance targets 15 m/s and 6°. Bank and heading stay within ±3°, lateral CG displacement within ±2 m.
3. Raise the **lowest point of the declared aircraft envelope** above the horizontal plane 15 m above the flat runway. The CG alone is insufficient. Record the 10 ms crossing bracket, CG position, lowest part and its position separately.
4. Keep the whole envelope above that plane for at least 0.5 s and still satisfy the three-second climb window. Battery, aerodynamic and actuator limits must remain supported. End within 30 s by default and 400 m forward CG distance; these are development mission limits, not runway dimensions.

The climb window and clearance hold are checked at RK stages and accepted substep endpoints. These are numerical checks with refinement evidence, not a continuous-time collision certificate. The 15 m plane is not a vertical wall at a fixed runway-end distance. This result does not establish obstacle passage, a clear runway corridor for the entire wingspan, or landing safety.

## Physical envelope

`aircraft-clearance.js` declares component boxes in the original trainer's geometry frame, transforms them relative to its fixed CG, and evaluates their maximum downward extent after the full quaternion rotation. All lengths are metres. It uses exact support extrema for those boxes, wheel spheres and the finite-thickness propeller swept disk; there is no angular sampling in the clearance calculation.

| Component | Declared bound |
| --- | --- |
| Main wing | Geometry x −0.03…0.38, y ±0.92, z −0.03…0.18 m |
| Horizontal tail | x 0.89…1.14, y ±0.37, z −0.025…0.09 m |
| Vertical tail | x 0.93…1.19, y ±0.04, z 0…0.33 m |
| Fuselage | x −0.454…1.158, y ±0.075, z −0.095…0.055 m |
| Propeller | 0.1524 m radius swept disk; assumed 0.005 m axial half-thickness |
| Wheels / struts | Assumed 0.03 m wheel-radius spheres, centres 0.03 m above contact stations; explicit strut boxes |

The boxes intentionally include empty space. They cover wing thickness, twist and bounded control travel. A separate check meshes the pinned AeroSandbox geometry with explicitly deflected airfoil coordinates at 27 control combinations. This is a geometry consistency check, not measurement of a real trainer. The rigid wheel envelope is used for airborne clearance; the existing compliant contact-point model still governs the ground roll. Flexibility, gear retraction/compression geometry and unknown hardware protrusions are excluded.

## Controller and integration

The outer guidance adjusts pitch for flight-path error and throttle for airspeed error, with bounded integral correction. The existing moment-based attitude controller converts that request to elevator, aileron and rudder. The same rate limits, motor torque, offset thrust, battery accounting and aerodynamic bounds remain active. No height, position or velocity is prescribed.

The exact existing contact solver runs through the first-liftoff checkpoint. Once its wheel gap is at least 0.1 m and CG height at least 0.5 m, the airborne RK4 solver uses 2.5 ms substeps and a 10 ms controller period. Every stage checks wheel separation and the full envelope against the ground. A contact or unsupported airflow stops the run; it does not switch to an invented trajectory. The airborne solver adds no wheel loads because every accepted stage has zero contact load.

| Refinement comparison | Fixed maximum difference |
| --- | --- |
| Clearance bracket upper time | 0.02 s |
| CG forward distance at clearance | 0.05 m |
| Terminal position, each coordinate | 0.02 m |
| Terminal angular rate, each axis | 0.002 rad/s |

Compare 2.5, 1.25 and 0.625 ms airborne steps. The existing separate three-step contact refinement remains required. Preserve the first-liftoff history bit-for-bit at the default settings. Test no-power and too-short-duration failures explicitly. Smaller numerical differences do not establish real-aircraft accuracy.

## Supported scope

Original 2.2 kg trainer, fixed balance/inertia, calm sea-level air and flat dry runway. Weather and payload sliders from the public simulator are not inputs to this development run. AeroSandbox 4.2.10 / NeuralFoil 0.3.3 remain pinned. Propulsion, gear and geometry bounds are assumptions; measured flight validation is still absent.

Upstream: [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox). Local aircraft definition: `simulation/trainer_3d_model.py` and `simulation/aircraft_model.py` in the source archive.
