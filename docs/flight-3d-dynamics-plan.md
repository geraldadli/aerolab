# Item 1 — from planar takeoff to full aircraft motion

The main Firebase flight page replays the verified true-scale trainer in calm air and a 0.10 m/s crosswind from either side. All three hosted replays passed the departure checks. [Aircraft Flight](https://virtual-aerospace-lab-f22bb.web.app/flight.html) · [Design & weather lab](https://virtual-aerospace-lab-f22bb.web.app/flight-design-lab.html) [Crosswind takeoff checkpoint](flight-crosswind-takeoff.md)

## Objective

Stage 1E is complete for the three hosted trainer cases. Flight details, force arrows and the run download use the same accepted sample. The download records the selected index and the full trace with run inputs and provenance. [Release verification](aircraft-flight-continuation.md#resume-prompt)

Calculate the trainer's motion forward, sideways and vertically, plus bank, nose angle and heading. These six freedoms are commonly called **6DOF**. The 3D view must display those calculations, and real-size inspection must be available. Keep automatic takeoff and the simple sliders as the default workflow; a manual flight game is not required for this milestone.

The first supported mission remains runway acceleration → rotation → initial climb to the defined 15 m clearance target, initially in calm air and then steady wind with a sideways component. Gusts, measured propulsion, stall recovery and flexible structures are subsequent bounded improvements. An initial 6DOF model can still have assumed inputs; it must identify them.

## What the existing code can and cannot supply

The current state contains `x, z, vx, vz, theta, q` and an elevator setting. `q` is pitch rate. It lacks lateral position/velocity, bank/heading and roll/yaw rates. Data grids contain lift, drag and pitch moment over Reynolds number, angle and elevator. A sampled directional-stability value is an eligibility check, not a complete side-force/roll/yaw model.

The trainer describes component masses, positions and pitch inertia. Full rotational motion needs all three inertias and their coupling terms, with defensible component geometry. The current aircraft has an explicit elevator but no aileron or rudder controls in the generator. Ground roll constrains vertical motion and uses longitudinal rolling resistance; lateral contact and steering are absent.

The renderer applies 2.5× geometry scaling, visual lane separation and height offsets. These are display choices. Its camera yaw is not aircraft yaw. Replacing the drawing technology would not address the missing physics.

## Stages and exit checks

| Stage | Deliverable | Exit check |
| --- | --- | --- |
| **1A — freeze the contract** | Versioned 2D reference, coordinate/units document, 3D state/load schema, data-source and assumption ledger | Old benchmark reproducible; every state and force has units, frame, sign and reference point; tracked height and obstacle rule defined |
| **1B — verify free rigid-body motion** | A small browser-independent 6DOF kernel with full inertia and rotation-safe orientation | Analytical force/torque and conservation tests, timestep convergence, frame transformations and an independent reference pass before aircraft integration |
| **1C — give the trainer lateral physics** | Versioned component inertia, aileron/rudder geometry and bounded aerodynamic forces/moments including sideways flow and rotation rates | Symmetry, control signs, units and reference points checked; generated data compared with direct pinned AeroSandbox at held-out conditions; unsupported states fail explicitly |
| **1D — take off under control** | Ground contacts, friction/steering, actuator limits, automatic takeoff control and steady vector wind | Ground reactions remain physical; liftoff/contact events converge; calm, signed crosswind and control-limit scenarios behave consistently; departures and failures stay visible |
| **1E — show and export the same motion** | Real pose, lateral path, bank/heading readouts, matching forces, true-scale mode and versioned exports | No invented bank/yaw animation; view choices do not alter physics; rotation interpolation and replay tested; exported run reproduces the displayed calculation |
| **1F — accept a bounded release** | Comparison report, browser checks and updated limitations | All stated numerical gates pass; changes from the 2D benchmark are explained; validation status and remaining omissions visible; only then enable the mode |

Stages are sequential checkpoints, not claims of six finished features. Stages 1A/1B passed independently before the full regression suite. Stage 1C now passes its bounded trainer-data gates; the first stage 1D airflow/contact slice also passes its numerical gates. Low-speed model calibration and virtual gear tuning now pass. The first bounded calm-air controller now passes acceleration/rotation/liftoff gates. Sustained climb and conservative whole-aircraft plane clearance now pass, with a separate exact-sample 3D replay. Finite obstacles and runway corridor checks now pass in that replay; production integration and broader scenarios retain separate gates. Do not expose a partly wired crosswind slider that merely rotates the aircraft mesh.

## Recommended implementation decisions

**Retain the current solver as the named legacy reference.** Introduce separate pure modules for rigid-body integration and the 3D trainer adapter, rather than replacing the current takeoff loop in place. Keep data generation in pinned Python/AeroSandbox and browser runtime in JavaScript. New files and module names will be finalized during 1A; add them to the service-worker and deployment allowlists only when integrating a tested release.

**Choose one documented dynamics frame.** Proposed convention: body x forward, y right, z down; local runway/world x forward, y right, z down; displayed height is the negative world-down coordinate relative to a declared runway datum. Convert AeroSandbox geometry (x aft, y right, z up), forces, moments and inertia explicitly at boundaries. A visual arrow or sign convention must never be assumed from its name.

**Use a normalized quaternion for orientation internally.** It represents 3D rotation without the singularity of an Euler-angle state near vertical pitch. Show bank/pitch/heading as readable output. Use rotation-aware interpolation for replay, not the existing arithmetic interpolation of every field. Quaternion sign-equivalent states and heading wrap-around must be tested.

**Keep the dynamics and force models separate.** Integrate position, velocity, orientation and angular rates from summed forces/moments. For a rigid body, rotational acceleration includes the coupling between angular velocity and inertia. Aerodynamics, thrust, gravity and wheel contacts each contribute explicit loads. A controller commands finite actuators; it does not directly set aircraft attitude. Start with RK4 in free flight and event-aware contact handling; prove convergence rather than relying on the integrator name.

**Distinguish airspeed from ground motion.** Derive air-relative velocity by subtracting the wind vector from ground velocity, then transform it into body axes. In a crosswind the aircraft's nose direction, air-relative direction and ground track need not match. Record all three where useful.

**Do not invent missing inertia or lateral coefficients.** Estimate component inertias from declared dimensions/distributions first, marking them assumed until measured. Add explicit aileron/rudder geometry and physical travel/rate assumptions as a versioned trainer revision. Full data includes side force, roll/yaw moments, control effects and rate-dependent response. Investigate a bounded baseline-plus-derivative model before a large multidimensional grid; accept it only if off-grid direct comparisons justify the range. Low-speed/reverse-flow and low-confidence states need explicit treatment.

**Treat landing gear as physics.** Define contact locations, runway normal, normal reactions, rolling/lateral friction and steering. Contact loads must not pull the aircraft into the ground or add unaccounted energy. Define reset/stop behavior for a wing/propeller strike, runway departure or return to ground. Keep scoring and physical collision geometry independent of display scale. For a fair legacy comparison, document whether 15 m refers to the same reference point; do not silently change the definition and attribute the difference to aerodynamics.

**Carry provenance into every result.** Record aircraft/data revision, solver/controller version, integration settings, atmosphere/wind, initial state, control assumptions and any approximations encountered. Generated Python reference cases and browser outputs must use identical initial conditions and loads.

## Verification matrix

These are proposed engineering verification gates, not certification requirements or measured accuracy claims. Freeze case durations, units and tolerances before implementation; revise only with an explained numerical reason. Preserve the results in a machine-readable report.

| Check | Expected result | Initial acceptance target |
| --- | --- | --- |
| Frames and rotation | Transform there and back without changing a vector's length or meaning; heading wraps correctly | Relative/absolute unit-scale error ≤ 1e-10 in isolated transform tests |
| Mass properties | Symmetric positive-definite inertia, physically consistent principal moments, correct parallel-axis transformation | Reject invalid inputs; match independently computed simple-solid cases to floating-point tolerance |
| No force, no moment | Constant velocity; expected free rotation | Analytical motion agrees; no unexplained drift |
| Gravity-only motion | Known ballistic trajectory in the declared local frame | Compare against closed-form position/velocity with tolerances fixed for the chosen duration |
| Applied force and principal-axis torque | Known translation and angular acceleration from rest in isolated simple cases | Compare against analytical solutions before enabling coupled aero loads |
| Torque-free asymmetric body | Angular momentum and rotational energy conserved within integration error | Initial relative drift target < 1e-5 over a defined 10 s test; demonstrate refinement convergence |
| Orientation | Unit rotation throughout long replay/integration | Quaternion norm error ≤ 1e-10 after normalization; separately check orientation accuracy, not just norm |
| Symmetric calm case | No spontaneous lateral drift, bank or heading change under symmetric loads | During a defined 10 s free-flight fixture: lateral error < 1e-6 m and roll/yaw < 1e-6 rad, or investigate frame/asymmetry defects |
| Controlled disturbance | Finite bank/heading response and clear control saturation | Compare time histories with an independent calculation; no prescribed “pretty” outcome |
| Mirrored wind | Reversing crosswind mirrors a symmetric aircraft's lateral response | Only assert symmetry when propulsion/geometry/controls are intentionally symmetric; real propeller asymmetry may break it |
| New solver vs old | With lateral motion suppressed and matched legacy forces/contact/controller, recover the old planar case | Compare full histories and events; target < 1% difference in clearance distance, with differences investigated |
| Timestep and event convergence | Smaller steps approach stable results | Test at least three refinements; target < 0.5% change in takeoff distance/time on the final pair. Set separate lateral/attitude tolerances so small denominators do not hide errors |
| Data boundary and failure | Unsupported aero, nonfinite state, unreachable target or invalid inertia cannot be a green pass | Explicit reason and last valid state; no silent extrapolation or substituted successful trace |
| Contact and clearance | Ground loads have valid directions and no artificial energy gain; event timing is stable | Independent simple contact fixtures plus full-run refinement and geometric checks |
| Replay and forces | Drawn position/orientation, force vectors and saved samples describe one state | Match exported state/load values within documented interpolation tolerance; display scale changes leave results bit-identical |

Use [AeroSandbox's rigid-body equations](https://aerosandbox.readthedocs.io/en/master/autoapi/aerosandbox/dynamics/rigid_body/index.html) as one cross-implementation reference where conventions match. The installed pinned source is the implementation reference; public docs currently identify a different version. Select suitable [NASA 6DOF check cases](https://www.nasa.gov/centers-and-facilities/nesc/6dof-check-cases/) where their specified frame, atmosphere and gravity assumptions can be reproduced. Merely linking NASA, or using AeroSandbox as both generator and checker, is not independent physical validation.

## User-facing behavior

Keep the ATC layout, large scene, simple weather/payload sliders and original-versus-selected comparison. Once ready, add wind direction/sideways wind with a visible reference to runway heading. Do not add a cockpit's worth of controls to the main panel.

Offer real-size inspection and a clearly labelled enlarged comparison view. In real-size mode, aircraft geometry, ground datum and physical lateral position drive the rendering; any comparison offset must be disabled or unmistakably separated from physical distance. Add bank, heading and sideways displacement only where they help explain the current run. Side force becomes relevant alongside lift, drag, thrust and weight; the displayed total must match the solver. Ground contact forces can be a separate optional overlay.

Green means the defined calculation checks passed. It must not conceal unsupported states or missing validation. A useful result can say “computed, outside validated conditions” without pretending to know a confidence percentage.

## What completing item 1 will mean

Allowed claim after the gates pass: **“The trainer calculates full rigid-body motion within the stated model envelope, including lateral motion and roll/yaw, and the 3D view follows that result.”**

Still conditional: exact real-aircraft takeoff distance, maximum crosswind, structural safety, handling qualities, stall behavior and battery endurance. Those require the subsequent work and matching evidence in the register. The next development session starts at 1D, not Feather, and does not change the public app until a coherent tested slice is ready.
