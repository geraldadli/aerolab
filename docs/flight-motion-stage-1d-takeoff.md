# Stage 1D — first calm-air takeoff controller

Checkpoint, 16 November 2026. **137 tests pass.** The separate 3D development model now accelerates under an explicit propulsion model, rotates through rate-limited controls, leaves the runway through physical wheel separation, and reaches a small initial-climb target. The public website and its existing simulation remain unchanged.

![Recorded airspeed, CG height, pitch and wheel reactions through the first calm-air takeoff](assets/takeoff-controller-verification.png)

*Diagnostic plot of the computed model run, not a screenshot or flight measurement. Orange marks the rotation command; green marks the end of the all-wheel separation bracket. The CG starts about 0.176 m above the runway because the wheels support it.*

## The three steps that passed

| Step | What the calculation did | Recorded result |
| --- | --- | --- |
| Acceleration | Throttle increased at a finite rate; thrust accelerated the trainer while all wheels still carried load | 8.54 m/s after 1.88 s |
| Rotation | Elevator produced a nose-up moment; the nose wheel separated while main wheels remained loaded | Command at 2.31 s / 11.01 m/s; rotation established at 2.46 s |
| Liftoff and initial climb | All wheel stations cleared the runway, stayed separated, and the aircraft continued upward | Separation bracket **2.53–2.54 s**, at **12.13 m/s** and **13.22 m** forward distance |
| End of this milestone | CG height at least 0.5 m, every wheel gap at least 0.1 m, upward velocity and at least 0.25 s continuous separation | **3.22 s**, **0.502 m CG height**, **22.22 m** forward distance |

The end state has 14.00 m/s airspeed, about 1.03 m/s upward velocity and 3.97° pitch. Computed battery energy is **0.212 Wh**, including avionics. These are illustrative model predictions. Do not compare the 13.22 m liftoff distance with the old 50.6 m distance to clear a tracked 15 m height: they have different endpoints.

The accepted scope is deliberately specific: empty 2.2 kg trainer, reference sea-level air, no wind, flat stationary dry runway and the existing assumed gear. Unsupported scenario options are rejected rather than silently treated as calm air. This does not establish sustained climb, a 15 m obstacle clearance, crosswind handling, payload capability or measured aircraft accuracy.

## Propulsion now supplies the force

The new model replaces the previous synthetic 5 N acceleration fixture in this controller. It uses the existing illustrative trainer assumptions: 350 W electrical rating, 0.3048 m propeller diameter, motor efficiency 0.85 and disk-power factor 0.70. A finite static-thrust solution follows from actuator-disk momentum theory. At forward speed, thrust is solved from disk power rather than dividing power by zero near rest. [NASA's propeller-thrust overview](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/propeller-thrust/) describes the underlying simplified momentum approach.

The code solves `P_disk = T*(V_axial + v_i)` with `v_i = sqrt(V_axial²/4 + T/(2*rho*A)) − V_axial/2`. Local propeller airflow includes aircraft rotation at the motor location. Thrust acts at that location, giving the corresponding pitch moment. Shaft torque is `P_shaft/omega`, with equal-and-opposite roll reaction on the aircraft. The explicit assumed speed relation is `RPM = 10000*sqrt(electricalPower/350)`; this is **not a measured motor/propeller map**. Aileron and rudder commands counter the resulting lateral moments through the aerodynamic model.

Motor power never exceeds 350 W; battery draw includes a separate 5 W avionics load. Energy integrates the throttle ramp, including crossings of a reduced power ceiling. The usable budget remains the illustrative 74 Wh × 0.8. Battery voltage/current dynamics, propwash, P-factor, rotor acceleration torque, gyroscopic inertia, windmilling drag and ground effect remain absent. The constant disk-power factor is an engineering approximation across speed.

## Commands take time to become control motion

| Control | Position range | Maximum rate |
| --- | --- | --- |
| Elevator | −12° to 5° | 45°/s |
| Aileron | −4° to 4° | 60°/s |
| Rudder | −4° to 4° | 60°/s |
| Throttle | 0–1 | 0.6 per second |

Requested, limited and achieved values are separate. Saturation and rate-limit flags remain in the trace. The integrator evaluates the achieved ramp position at every RK4 substage; the controller never assigns aircraft pitch, bank, heading or height directly. Exact targets are snapped only when an actuator physically finishes its ramp, avoiding floating-point overshoot of a position limit.

The controller runs every **10 ms**, independently of contact substeps. During acceleration it holds elevator neutral and requests full throttle. Lateral moment control begins at 7 m/s. At the declared **11 m/s rotation setpoint**, it requests 5° pitch and throttle 0.45. After all-wheel separation it requests flight-path angle + 3° pitch and throttle 0.40. Throttle still takes time to reach those values. The 11 m/s setpoint is a development choice, not a measured or approved rotation speed.

Pitch feedback requests a bounded pitch rate (±0.15 rad/s), then a moment using the full inertia matrix and angular coupling. During rotation it accounts for the actual wheel pitch moment. Elevator is selected within the aerodynamic response model. Roll/yaw feedback and local aileron/rudder moment sensitivities compensate shaft reaction and attitude error. Gains, setpoints, versions and model-source hashes are recorded in each verification run. This is an initial sampled controller, not a proof of stability over the full envelope.

## Wheel separation determines liftoff

Rotation is recorded as established once pitch exceeds 0.25°, the nose-wheel gap exceeds 1 mm and a main wheel still carries positive normal force. All-wheel liftoff requires **positive geometric gaps and zero reactions at every wheel**. Merely reaching lift greater than weight is not sufficient, and height is never clamped or forced upward. Recontact after first separation returns an explicit failure.

The normal reaction can reach zero before a compliant contact station fully leaves the surface. The controller therefore checks both geometry and force. Individual contact events retain substep time brackets; all-wheel separation is bracketed at the 10 ms controller/output clock. The default case maintains fully calibrated aerodynamic conditions throughout rotation and airborne confirmation. The initial near-rest part of the roll retains its existing explicit fallback labels.

The mission stops at 0.5 m physical CG height, not a complete-aircraft obstacle clearance. Structural guard points and over-compression checks remain active; they are not full mesh collision tests. There is a 150 m forward distance limit, but no accepted runway-width or departure envelope. Zero-wind operation is the only validated controller scenario in this slice.

## Evidence and failure behavior

Seven propulsion/actuator tests passed before controller integration. Acceleration and rotation were run as separate stopping checkpoints before accepting the liftoff run. Eight controller tests then checked the full sequence, limits, energy accounting, model provenance and failure cases. All prior **122 tests** remain passing: full total **137**, zero failures. Production hashes, existing trajectories and candidate rankings are preserved.

Three contact-step settings were compared: **0.5 / 0.25 / 0.125 ms**, with any existing stiffness reduction still applied and the controller clock held at 10 ms. For the finest pair:

| Comparison | Difference | Fixed gate |
| --- | ---: | ---: |
| All-wheel separation time | Same recorded bracket to numerical precision | 0.02 s |
| Relative liftoff distance | 5.18e-9 | 0.005 |
| Terminal position, worst component | 1.83e-6 m | 0.02 m |
| Terminal angular rate, worst component | 4.29e-6 rad/s | 0.002 rad/s |

These small differences establish numerical consistency for this fixture; they do not establish measured accuracy, exact substep event times or general controller stability. The stage-1C/low-Re data limits were not widened to make the controller pass.

Motor-off and 35 W limited-power runs both returned explicit time-limit failures in the specified **two-second test window**, retaining their last accepted state and never inventing rotation/liftoff. That short test does not prove a 35 W aircraft could never fly under any circumstances. Invalid scenario/settings and reverse propeller flow are rejected. Unsupported aerodynamic substages stop the run without advancing to a fabricated successful trace.

Full results, control histories, wheel loads, energy, event brackets, controller settings and source hashes are in the [verification report](flight-takeoff-verification.json). The [contract](flight-takeoff-contract.md) records the fixed gates.

## Source and reproduction

- [Propulsion](../simulation/runtime/trainer-propulsion.js)
- [Rate-limited actuators](../simulation/runtime/flight-actuators.js)
- [Calm-air controller and run API](../simulation/runtime/calm-takeoff.js)
- [Propulsion/actuator tests](../tests/propulsion-actuators.test.mjs)
- [Acceleration, rotation and liftoff tests](../tests/calm-takeoff.test.mjs)
- [Verification script](../scripts/verify-takeoff.mjs) and [plot script](../scripts/plot-takeoff.py)
- Upstream aircraft aerodynamics: [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox), pinned 4.2.10; the controller/propulsion code is AeroLab's development model.

```powershell
node --test tests/propulsion-actuators.test.mjs
node --test tests/calm-takeoff.test.mjs
npm test
node scripts/verify-takeoff.mjs
..\..\work\aerosandbox-env\Scripts\python.exe scripts/plot-takeoff.py
```

No new dependency was installed. The last command uses the existing pinned environment's Matplotlib. All runtime data is checked in; normal Node tests do not regenerate AeroSandbox tables.

## Resume from here

The requested first calm-air acceleration/rotation/liftoff controller is implemented. **Stage 1D and overall item 1 remain open**: extend and verify sustained climb and the agreed clearance definition, then prepare the stage 1E 3D pose/replay integration and bounded release checks. Keep the current website until that coherent slice is tested. Steering/braking, wider weather/payload/stall cases, measured propulsion and structural/clearance evidence remain distinct work. Feather remains deferred.

> Continue from the first calm-air takeoff checkpoint. All 137 tests pass and the public simulator is unchanged. The separate 3D controller uses explicit idealized propulsion, rate-limited controls and physical wheel separation, ending at 0.5 m CG height after sustained separation. Next verify sustained climb/clearance and prepare the 3D replay integration. Preserve existing benchmarks, aerodynamic bounds, failure visibility and numerical gates; do not call this measured flight performance or a completed 15 m takeoff mission.

Subsequent checkpoint: [sustained climb, whole-envelope clearance and development replay](flight-motion-stage-1d-climb.md), 17 November 2026. The original default run described here is preserved.
