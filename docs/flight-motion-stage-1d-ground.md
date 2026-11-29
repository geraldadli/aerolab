# Stage 1D — first airflow and wheel-contact checkpoint

Completed slice, 16 November 2026: low-speed airflow, compliant wheel contact and a combined unpowered ground-motion test bench. **109 tests pass.** Controlled takeoff has not started; stage 1D as a whole remains open. The public ATC simulator and its existing calculations are unchanged.

Subsequent checkpoint: [low-speed calibration and virtual gear tuning](flight-motion-stage-1d-calibration.md) now pass 122 tests. Use that handoff for the next controlled-takeoff milestone; the 109-test evidence below records the first ground slice.

## What the trainer can now calculate

| Situation | New development-model behavior |
| --- | --- |
| Parked in still air | Zero aerodynamic load; three wheels support the weight |
| Very slow or reversed airflow | Finite local lift/drag forces without dividing by aircraft speed |
| Rotation while nearly stationary | Each surface sees its own airflow and produces a moment |
| Unpowered rolling | Rolling resistance and air drag slow the aircraft |
| Sideways sliding or crosswind | Side force, wheel friction, bank and yaw respond to the calculated loads |
| Small drop onto the runway | Springs compress, damping removes energy, and the trainer settles |
| Wheel unloading | Reaction goes to zero; wheels can leave the surface |
| Excessive compression or a structural guard hitting the ground | Explicit failure; no successful trace or artificial height clamp |

These calculations are available in the source modules, not enabled in the website. Aircraft configuration remains the empty 2.2 kg original trainer. Payload-dependent mass/CG, the optimized design family and Feather are still outside this new ground bench.

## Low-speed airflow: usable equations, explicit uncertainty

The stage 1C table remains unchanged. Below 8 m/s, a separate distributed-surface approximation handles forward, sideways and reverse flow. Between 8 and 10 m/s, smoothstep blending transitions to the existing AeroSandbox adapter; at 10 m/s and above, its outputs are used unchanged. Above 8 m/s, all existing angle, Reynolds-number, control and rotation-rate limits still apply. Unsupported crosswind or rotation throws rather than silently switching back to the approximation. Low-speed local surface flow is limited to 15 m/s, including rotation.

There are four wing samples, two horizontal-tail samples, one fin sample and three equivalent fuselage drag samples. Positions and areas follow the illustrative geometry; no mass is added. The wing samples retain assumed incidence/dihedral and camber. Achieved aileron, elevator and rudder positions modify the appropriate surface's effective angle. The local velocity is the air-relative CG velocity plus `omega cross offset`. No propwash, ground effect or actuator lag is included.

For each lifting sample, resolve local velocity into chord, normal and span directions. Lift is perpendicular to chord-normal airflow; drag opposes it. The assumed lift slope is `a = 2*pi/(1 + 2/AR)`, with bounded all-angle coefficient `CL = 1.2*tanh(a*sin(2*alpha)/(2*1.2))`. Drag uses `CD = 0.025 + CL²/(pi*0.8*AR) + 1.8*sin(alpha)²`; separate spanwise drag uses coefficient 0.08. Fuselage resistance uses explicit equivalent drag areas. These values are **engineering assumptions**, not fitted or measured low-Re data. The force law remains finite at zero flow and dissipates total translational/rotational energy in still air; that does not establish physical accuracy.

The [14-point comparison ledger](flight-ground-verification.json) compares this approximation with direct AeroBuildup at 1, 2, 4, 6, 8, 9 and 10 m/s, at 0° and 4° angle of attack. Largest absolute component differences were **3.0551 N** and **0.54085 N·m**. There is deliberately no accuracy pass label for those comparisons. Direct AeroBuildup at low Reynolds number is also not a substitute for measurements. This discrepancy is an active calibration task before meaningful takeoff-performance claims.

Upstream aircraft aerodynamics: [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox), pinned 4.2.10. The new low-speed runtime is AeroLab code, not an AeroSandbox-generated low-speed data table.

## Wheels: contact rather than an imposed ground height

The assumed tricycle arrangement is expressed from the CG in forward/right/down body coordinates:

| Station | Position, m | Spring, N/m | Damper, N·s/m |
| --- | --- | ---: | ---: |
| Left main | −0.08, −0.22, 0.18 | 2,500 | 35 |
| Right main | −0.08, 0.22, 0.18 | 2,500 | 35 |
| Nose | 0.40, 0, 0.18 | 1,000 | 14 |

These are uncompressed contact stations, not wheel centres. At rest, each main wheel carries 5/12 of the weight and the nose wheel 1/6. Static compression is about **3.596 mm**. Maximum supported compression is 35 mm, but a structural guard can trigger earlier. Guard points cover wing tips, tail, belly and propeller bottom; they are not complete mesh collision detection. The existing gear mass budget is retained.

A compressed station applies `max(0, k*compression + c*compressionRate)` upward. Velocity includes aircraft rotation, and moments use the actual station offset. No force attracts an airborne or rapidly unloading wheel to the runway. Spring energy is tracked explicitly. This compliant-point method permits small numerical penetration; it is not a rigid tyre or suspension-geometry model.

Rolling coefficient is 0.035 and lateral coefficient 0.6, with a 0.05 m/s smooth slip scale and a combined friction ellipse. Forces always oppose sliding. This regularization produces low-speed creep: **true static friction, wheel spin, braking and steering are not implemented**. All runway/gear values are assumptions for a flat, stationary, dry surface.

The spring/damper approach is consistent with the general method described in [JSBSim's gear documentation](https://jsbsim-team.github.io/jsbsim/python/FGLGear.html). AeroLab does not import JSBSim or reproduce its more complete tyre/friction solver.

## What passed, and what the checks mean

The steps were tested separately before combining them: **9 airflow tests**, then **13 wheel tests**, then **7 combined tests**. All **80 earlier tests** still pass, including the frozen production asset hashes, 27 design rankings and 14 existing trajectories. Full total: **109**, zero failures.

| Numerical check | Result |
| --- | --- |
| Drop and settle, 2 seconds | Final vertical speed about 3e-14 m/s; weight-balance error at reported precision 0 N |
| Drop energy | No increase above initial mechanical energy in sampled output |
| Independent compression check | Matches a closed-form damped oscillator within the fixed position/velocity gates |
| Three contact substep settings | 0.5, 0.25 and 0.125 ms requested; stability estimate reduces the coarsest to about 0.435 ms |
| Finest-pair final position difference | 2.21e-7 m, below 1e-4 m gate |
| Finest-pair final velocity difference | 1.404e-5 m/s, below 1e-3 m/s gate |
| Reversed 3 m/s crosswind | Mirrored position error 0 m; angular-rate error about 4.3e-19 rad/s |
| Supported environment checks | Calm, headwind, tailwind and crosswind at densities 0.9 and 1.225 kg/m³ |
| Unsupported conditions | Rejected without returning or mutating a new accepted state |

RK4 reevaluates forces at every substage. The contact wrapper restricts output steps to 20 ms and internal steps to at most 0.5 ms, with a conservative stiffness/damping reduction and an explicit computation budget. There is no claim that this estimate proves stability for arbitrary hardware or impact conditions.

Contact entry has a damping-force jump. An initial extra assertion expecting strictly monotonic error reduction failed: error depends on where contact falls within each step. A finer diagnostic run confirmed small bounded errors. The tests use the original absolute position, velocity and event-time gates, with no tolerance increase, and an added closed-form compression reference. Do not claim fourth-order convergence through contact. Events report endpoint time brackets, not exact impact times; transitions wholly inside a substep are not separately resolved.

See the [contract](flight-ground-contract.md), [machine-readable report and source hashes](flight-ground-verification.json), and [previous trainer checkpoint](flight-motion-stage-1c.md). Numerical pass status refers to these equations and fixtures, not measured handling limits or aircraft safety.

## Source and reproduction

- [Low-speed airflow](../simulation/runtime/low-speed-air.js)
- [Wheel contact and substepping](../simulation/runtime/wheel-contact.js)
- [Combined trainer bench](../simulation/runtime/trainer-ground.js)
- [Airflow tests](../tests/low-speed-air.test.mjs), [wheel tests](../tests/wheel-contact.test.mjs), [combined tests](../tests/trainer-ground.test.mjs)
- [Direct comparison generator](../simulation/reference_low_speed.py)
- [Verification script](../scripts/verify-ground.mjs)

From the source directory:

```powershell
node --test tests/low-speed-air.test.mjs
node --test tests/wheel-contact.test.mjs
node --test tests/trainer-ground.test.mjs
npm test
node scripts/verify-ground.mjs
```

The checked-in comparison fixture makes verification possible with Node alone. To regenerate it with the existing pinned workspace environment:

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
..\..\work\aerosandbox-env\Scripts\python.exe simulation/reference_low_speed.py
```

An extracted source archive needs a Python environment created from `simulation/requirements-lock.txt` if regenerating direct references. No new dependencies were installed for this slice.

## Resume here, before controlled takeoff

1. Calibrate or replace the assumed low-speed surface model, resolve the recorded force/moment discrepancies, and verify the larger angle/rate envelope needed during acceleration and rotation.
2. Add and test the remaining tyre/actuator behavior needed for steering, braking and finite control response. Keep gear/CG assumptions explicit.
3. Add propulsion with declared thrust/torque assumptions, then a takeoff controller. Test contact/liftoff events and full-run refinement before UI integration.

> Continue from the stage 1D ground checkpoint. Low-speed airflow and compliant wheel contact are implemented as a separate unpowered development bench; all 109 tests pass and the live planar simulator is unchanged. Stage 1D is only partly complete. Address low-speed aerodynamic calibration and missing ground/actuator behavior before controlled takeoff. Preserve the numerical gates, explicit failures and legacy regression. Keep Feather deferred and measurements distinct from model comparisons.
