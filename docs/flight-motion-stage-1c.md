# Stage 1C — give the trainer a body and lateral controls

Implementation checkpoint, 16 November 2026. The new trainer model stays separate from the public simulator. The live ATC interface, original-versus-selected takeoff and weather/payload sliders retain their existing calculations. Ground handling has not started.

Subsequent checkpoint: the [first stage 1D airflow/contact slice](flight-motion-stage-1d-ground.md) is now implemented, with 109 tests. Use that checkpoint to resume; the evidence below records stage 1C.

## What changed, in plain language

| Addition | What it means |
| --- | --- |
| Full mass properties | Mass, balance point and resistance to rotation around all three axes, including coupled rotation |
| Ailerons and rudder | Wing controls can create bank; the tail control can turn the nose |
| Six aerodynamic outputs | Forces forward/sideways/vertically and moments that roll/pitch/yaw the trainer |
| Air-relative calculations | The model uses aircraft motion relative to the wind, rather than ground speed alone |
| Bounded adapter | Unsupported angles, speeds or controls stop the calculation instead of producing a reassuring extrapolated result |

This is `trainer-3d-v1`, the original-span, empty 2.2 kg trainer. It is not yet the full 27-design family or a payload-variable model. Component masses and balance are retained; dimensions and uniform mass distributions are explicitly assumed, not measured. Splitting the wing for outer-half ailerons can also change its neutral aerodynamic prediction, so the new revision does not claim identical aerodynamics to the old trainer.

## Mass and controls

Seven finite component distributions are combined with the parallel-axis theorem. The AeroSandbox result is checked independently by the JavaScript mass combiner. Body axes point forward, right and down. The centre is `[-0.1315, 0, -0.00525] m` relative to the body-oriented geometry origin; the dynamic state itself tracks the combined centre of mass.

Full inertia about that centre, in kg m²:

```text
[ 0.1626508000, 0,            -0.0094396750 ]
[ 0,            0.2584416208,  0            ]
[-0.0094396750, 0,             0.4075869458 ]
```

The off-diagonal entries mean roll and yaw can influence one another. The old pitch inertia is not copied onto other axes. Each component's dimensions and evidence label are in the generated model.

Positive aileron raises the right trailing edge and lowers the left: nominal right bank. Positive rudder gives nominal nose-right yaw. Positive elevator is trailing edge down: nominal nose-down moment. Ailerons cover 0.45–0.90 m of each semispan with a 75%-chord hinge; elevator and rudder hinges are at 70%. Inputs are achieved surface positions; servo speed, limits and control logic still need their own model.

## Aerodynamic data and limits

Upstream: [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox), pinned **4.2.10**, with NeuralFoil **0.3.3**. The project-specific trainer is defined in [trainer_3d_model.py](../simulation/trainer_3d_model.py), rather than a separate real-aircraft case repository.

The generator uses AeroBuildup body-axis `F_b` and `M_b`, producing `CX_body, CY_body, CZ_body, Cl_body, Cm_body, Cn_body`. AeroSandbox's wind-axis CY must not be substituted for the body-axis side force. Forces scale with dynamic pressure and area; moments also use the matching span/chord reference length. All moments refer to the fixed trainer CG.

| Supported input | Initial numerical envelope |
| --- | --- |
| Airspeed | 8–30 m/s, forward airflow |
| Reynolds number | 100,000–800,000 |
| Angle of attack | −4° to 8° |
| Sideslip | ±3° |
| Elevator | −12° to 5° |
| Aileron / rudder | ±4° each |
| Normalized roll / yaw rate | ±0.01 |
| Normalized pitch rate | ±0.003 |

All bounds apply simultaneously. Normalized rates are `p*b/(2V)`, `q*c/(2V)` and `r*b/(2V)`; they express rotation relative to airspeed and aircraft size. These are support limits for the approximation, not measured handling limits or mechanical travel limits.

The dataset has 11 Reynolds × 25 angle × 18 elevator samples. At each sample, 85 terms describe individual control/rate responses through fourth order and selected interactions between pairs. Interpolation uses log(Re), angle and elevator. It remains an approximation, with no higher multi-input terms. The 23.3 MB uncompressed development dataset stays outside `dist`; packaging, startup cost and browser performance need attention before release.

## Verification and corrections

**80 tests pass**, zero failures: 43 existing, 2 frozen-baseline, 22 rigid-body and 13 trainer-model tests. All 27 production assets match their frozen hashes; all 27 original rankings and 14 full trajectories across seven condition sets reproduce the baseline. No production files or Firebase release changed.

**1,842 direct AeroSandbox comparisons pass**: 842 development checks, 500 rechecked after interpolation refinement and 500 fresh checks. This establishes numerical agreement with the generating model, not measured aircraft accuracy or a guaranteed error bound between tested points.

| Coefficient | Worst absolute error | Fixed gate |
| --- | ---: | ---: |
| CX_body | 0.0004866 | 0.004 |
| CY_body | 0.0013662 | 0.008 |
| CZ_body | 0.0042516 | 0.035 |
| Cl_body | 0.0014270 | 0.004 |
| Cm_body | 0.0045629 | 0.008 |
| Cn_body | 0.0007124 | 0.004 |


The original broad quadratic envelope failed 102 of 210 checks. Narrowing the envelope and refining angle/elevator sampling still left 65 of 842 checks failing. Fourth-order single-input and pair terms passed those 842, but a new 500-point batch found one pitch-moment interpolation error. Evaluating the approximation at that exact Reynolds/angle/elevator showed a much smaller error, so the Reynolds grid was refined with geometric midpoint samples. The 500 points were rechecked and a further fresh 500-point batch added. Error thresholds were never increased. These historical failed reports remain available:

- [Broad envelope](flight-trainer-3d-rejected-envelope.json)
- [Narrow quadratic approximation](flight-trainer-3d-rejected-quadratic.json)
- [Coarse Reynolds interpolation](flight-trainer-3d-rejected-interpolation.json)

Other checks cover component inertia, control signs, mirror symmetry, nominal rate damping, correct load scaling, wind/frame conversions, invalid data and unsupported-state rejection. A short **0.05-second** free-flight fixture starts at balanced forces/moment with explicit synthetic thrust, then applies small controls. Mirrored responses and timestep refinement are checked. This verifies local response; it does not establish long-term stability, recovery or a usable autopilot. The synthetic trim fixture is not production propulsion or takeoff control.

## Reproduce and inspect

Use the existing pinned environment from the workspace; no new dependency was installed. From the source directory:

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
..\..\work\aerosandbox-env\Scripts\python.exe simulation/generate_trainer_3d.py
..\..\work\aerosandbox-env\Scripts\python.exe simulation/reference_trainer_3d_holdout.py
node --test tests/trainer-3d.test.mjs
npm test
node scripts/verify-trainer-3d.mjs
```

For an extracted source archive, create an environment using `simulation/requirements-lock.txt` and substitute its Python executable. Node tests use the checked-in generated fixtures and need no Python regeneration.

- [Model and assumed component dimensions](../simulation/trainer_3d_model.py)
- [Dataset generator](../simulation/generate_trainer_3d.py)
- [Additional direct validation generator](../simulation/reference_trainer_3d_holdout.py)
- [Runtime adapter](../simulation/runtime/trainer-3d.js)
- [Stage tests](../tests/trainer-3d.test.mjs)
- [Contract and fixed gates](flight-trainer-3d-contract.md)
- [Verification report with source hashes](flight-trainer-3d-verification.json)

## Next gate: 1D, ground handling and controlled takeoff

**This adapter cannot begin a runway roll at zero speed.** First extend and verify the aerodynamic treatment for low speed, larger sideslip/rates and reverse airflow where needed. Then implement contact geometry, physical wheel reactions, friction/steering, actuator response and takeoff control. Keep each stage testable and preserve the existing solver as the regression reference. Do not enable public crosswind or replace the renderer until the complete supported run and its failure states are verified.

Mass dimensions still need measurements; aerodynamic predictions still need matched wind-tunnel/flight evidence. Propwash, propeller torque, measured motor maps, flexibility, gusts and payload-dependent CG/inertia are not supplied by this checkpoint. Overall item 1 remains open, and Feather remains deferred.

Resume prompt:

> Read this checkpoint, the trainer contract and the item 1 plan. Stage 1C has a separate bounded original-trainer model; the public planar simulation is preserved. Begin 1D with explicit low-speed/ground-contact contracts and isolated tests before controlled takeoff. Keep assumptions visible, preserve unsupported-state failures, and do not claim measured aircraft validation.
