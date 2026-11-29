# Stage 1D — airflow calibration and virtual gear tuning

Checkpoint, 16 November 2026. **122 tests pass.** The new development bench now uses AeroSandbox-derived forward-flight loads at low Reynolds numbers and gear coefficients derived from explicit targets. The public website, original 27-design comparison, stage 1C data and first ground bench remain unchanged. Controlled takeoff is the next milestone, not a completed feature.

Subsequent checkpoint: the [first calm-air takeoff controller](flight-motion-stage-1d-takeoff.md) now passes 137 tests. Use that handoff to resume; the calibration evidence below remains its earlier prerequisite.

## The difference that mattered

| Original 14-case comparison | Before | After |
| --- | ---: | ---: |
| Largest absolute force-component difference | 3.0551 N | **0.03485 N** |
| Largest absolute moment-component difference | 0.54085 N·m | **0.006832 N·m** |

These cases span 1–10 m/s at 0° and 4° angle of attack. The comparison is against direct AeroBuildup for this same illustrative trainer. It is **model-to-model agreement, not flight-test accuracy**. The 1 m/s results remain partially blended and are labelled accordingly.

The first approximation had fixed low-speed coefficients, no Reynolds dependence and no separate airfoil pitching-moment contribution. Its small set of surface samples also did not reproduce AeroBuildup's complete-aircraft treatment. We replaced its forward-flight loads within the supported range with a six-component AeroBuildup extension rather than adjusting a single lift or pitch multiplier.

Upstream: [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox), pinned **4.2.10**, NeuralFoil **0.3.3**. Geometry still comes from AeroLab's [trainer model](../simulation/trainer_3d_model.py); this is not a new measured-aircraft case repository.

## What is calibrated, and where

The new `trainer-low-re-v1` dataset covers **Re 20,000–100,000**, joining the unchanged stage 1C table at Re 100,000. It uses 15 Reynolds values × 25 angle values × 18 elevator values, with the same 85-term perturbation representation and body-axis force/moment fields. It is about 31.9 MB uncompressed and stays outside production. Browser packaging/performance remain later release work.

| Table coordinate | Supported range |
| --- | --- |
| Angle of attack | −4° to 8° |
| Sideslip | ±3° |
| Elevator | −12° to 5° |
| Aileron / rudder | ±4° |
| Normalized roll / yaw rate | ±0.01 |
| Normalized pitch rate | ±0.003 |

This is a numerical support envelope, not a measured stall boundary. The runtime uses actual density, viscosity and air-relative speed to compute Reynolds number. At low speed it fades to the assumed model in the outer 10% of angle/rate ranges, avoiding clamping or extrapolation. Full calibration at low speed therefore requires the interior range, not merely being on a table edge. Re 20,000–21,000 is a smooth transition from the assumed near-rest model. Below it, and in low-speed reverse/sideways flow, the old distributed model remains explicitly assumed. Every result exposes `calibrationWeight`, `regime`, `calibrationReason` and `measuredValidation:false`.

The existing 8–10 m/s transition still supplies a smooth route to the stage 1C model near angle/rate boundaries. Above 8 m/s, unsupported states and Re below 100,000 fail explicitly; at 10 m/s and above, loads are identical to the original stage 1C adapter. Ordinary forward states in the interior now use AeroSandbox data well below 8 m/s.

**1,512 direct low-Re checks pass**: 500 development mixed cases, all 512 nine-coordinate corners and 500 fresh mixed cases. The coefficient gates were unchanged:

| Field | Maximum absolute error | Gate |
| --- | ---: | ---: |
| CX body | 0.0005811 | 0.004 |
| CY body | 0.0015284 | 0.008 |
| CZ body | 0.0041588 | 0.035 |
| Roll coefficient | 0.0010271 | 0.004 |
| Pitch coefficient | 0.0036446 | 0.008 |
| Yaw coefficient | 0.0007799 | 0.004 |

Two pitch checks failed on the initial Reynolds grid. Direct local polynomial checks showed that interpolation dominated the error; geometric midpoint Reynolds samples resolved it. The [initial failure report](flight-low-re-initial-check.json) is retained. A separate transition issue left a 0.131 N discrepancy in the 1 m/s case with the initial Re 20,000–40,000 blending band. Narrowing that band to 20,000–21,000 uses the newly verified data sooner and passes the original 0.10 N / 0.02 N·m ledger gates. The [contract](flight-calibration-contract.md) records this change; tolerances were not increased. Tests also check continuity at Reynolds, speed and angle boundaries, the shared Re 100,000 node, source hashes, corrupt inputs, zero/reverse flow and strict high-speed failures.

## Gear tuning: targets rather than unexplained constants

AeroSandbox aerodynamics does not identify tyre friction or strut compliance. With no hardware measurements, this pass is **virtual target tuning**, not measured gear calibration.

The baseline targets are **4 mm static compression** and **0.65 damping ratio in vertical heave**. Each main wheel supports 5/12 of the weight; the nose supports 1/6. For supported mass `m_i`, spring stiffness is `k_i = m_i*g/sag`; damping is `c_i = 2*zeta*sqrt(k_i*m_i)`. This sets the level vertical mode; it does not independently prescribe every pitch/roll damping mode.

| Wheel | Spring, N/m | Damper, N·s/m |
| --- | ---: | ---: |
| Each main | 2,247.36 | 59.00 |
| Nose | 898.94 | 23.60 |

Contact geometry, the 35 mm compression guard, regularized slip model and structural guard points are retained. A new initializer places the CG at the target compressed height, so a still-air parked trainer begins in force and moment balance. Payload and relocated-CG models remain unsupported.

Nine one-at-a-time sensitivity cases cover sag 3–6 mm, damping ratio 0.45–0.85, rolling coefficient 0.02–0.05 and lateral coefficient 0.4–0.8. These are assumed scenarios, not confidence intervals. All cases settled after two seconds and passed the fixed weight-balance/energy gates. Baseline sampled peak compression in the 1 cm drop was about **6.27 mm**. Peaks are sampled every 10 ms and are not hardware design loads.

Friction has a visible effect: in the wheel-only one-second coast test from 3 m/s, final speed ranged from **2.804 m/s** at rolling coefficient 0.02 to **2.510 m/s** at 0.05. Lateral resistance at 0.1 m/s slip ranged from **8.32 to 16.64 N** across the lateral-coefficient sweep. We retained the original 0.035 / 0.6 baseline instead of claiming one unmeasured value is optimal. Measurements of wheel loads/deflections, drop/ring-down motion and coast-down with aerodynamic drag accounted for are needed for physical calibration.

## A tested starting point for controlled takeoff

A separate acceleration fixture applies an explicitly synthetic **5 N forward force at the CG**, with zero control deflection, on the level runway. It starts from the new parked initializer, passes through the near-rest blend and low-Re join, crosses 8 m/s, and stops before commanded rotation:

| Fixture result | Value |
| --- | ---: |
| Ground speed reached | 8.502 m/s |
| Elapsed time | 4.60 s |
| Ground distance | 19.93 m |
| Minimum sampled wheel normal load | 1.92 N, still positive |
| Peak sampled pitch rate | 0.01222 rad/s |

The coarse/fine run differences were about 1.23e-11 m in final position and 5.04e-12 m/s in final velocity. A separate three-step drop-transient check gave finest-pair differences of 6.42e-8 m and 1.71e-6 m/s, within the unchanged contact gates. These are numerical fixture results, **not takeoff distance or motor performance**. No propeller model, automatic rotation, airborne controller or clearance claim is hidden in the test.

The full **122-test** suite includes the prior 109 tests, all preserved production assets/rankings/trajectories, and 13 new calibration/tuning checks. The original stage 1C direct comparisons remain valid. No deployment or interface changes were made.

## Source and reproduce

- [Low-Re generator](../simulation/generate_low_re.py)
- [Calibrated airflow adapter](../simulation/runtime/calibrated-air.js)
- [Gear target derivation and parked initializer](../simulation/runtime/calibrated-gear.js)
- [New development bench](../simulation/runtime/calibrated-ground.js)
- [Tests](../tests/calibration.test.mjs) and [explicit acceleration fixture](../tests/helpers/calibration-cases.mjs)
- [Verification report, nine sensitivity cases and provenance](flight-calibration-verification.json)

```powershell
node --test tests/calibration.test.mjs
npm test
node scripts/verify-calibration.mjs
```

Regeneration uses the existing pinned Python environment:

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
..\..\work\aerosandbox-env\Scripts\python.exe simulation/generate_low_re.py
..\..\work\aerosandbox-env\Scripts\python.exe -c "import sys;sys.path.insert(0,'simulation');from generate_low_re import references;references(20261120,'trainer-low-re-holdout-v1.json',False)"
```

For an extracted archive, create the environment from `simulation/requirements-lock.txt` and substitute its Python executable. No new dependency was installed.

## Next: the first bounded calm-air takeoff controller

Start with the fixed empty trainer, a level dry runway and calm air. Add an explicit motor/propeller force and torque model with provenance, then a rate-limited elevator and automatic acceleration → rotation → climb logic. Keep assumptions visible. Verify that rotation remains within the aerodynamic envelope, contacts unload physically, unsupported states stop the run, and the clearance definition is consistent. Compare three integration refinements through liftoff. Steering/braking, crosswind departures, payload changes and broader stall behavior need further gates before broadening that first case.

This advances items **1, 4, 7, 8, 10 and 11** in the improvement register without closing them. It does not address the 27-design search, structural completeness, cross-lab airfoil transfer or true-scale UI yet. Stage 1D, overall item 1 and the full 12-item program remain open; Feather stays deferred.

> Resume from this checkpoint and the calibration contract. Model-to-model low-speed calibration and virtual gear target tuning pass 122 tests; the production simulator is unchanged. Begin the bounded calm-air controlled-takeoff milestone using the calibrated bench, explicit propulsion and rate-limited controls. The 5 N acceleration fixture is only a numerical test, not the motor model. Preserve calibration labels, unsupported-state failures and legacy regression. Physical measurements and broader scenarios remain separate evidence tasks.
