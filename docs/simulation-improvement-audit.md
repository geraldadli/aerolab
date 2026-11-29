# AeroLab simulation improvement register

Audit checkpoint: 16 November 2026. **Audit and planning only, as requested. No flight equations, model data, interface or deployment changed.** The existing repository suite was rerun: 43 tests passed. That verifies its current assertions; it does not establish measured aircraft accuracy.

The active priority is to strengthen the existing trainer and aerodynamics tools before adding Feather. Start with item 1 using the [3D flight implementation plan](flight-3d-dynamics-plan.md). The five user-reported issues retain their numbers below. All remain open; completing this audit does not close them.

**Current checkpoint (17 November 2026).** The main Firebase flight page replays the verified true-scale trainer in calm air and a 0.10 m/s crosswind from either side. All three hosted replays passed the departure checks. [Aircraft Flight](https://virtual-aerospace-lab-f22bb.web.app/flight.html) · [Design & weather lab](https://virtual-aerospace-lab-f22bb.web.app/flight-design-lab.html)

## What we are trying to achieve

Problem 2 has started with a three-span search around the 2.00 m catalogue winner. The 2.05 m candidate had the shortest simulated distance to whole-aircraft 15 m clearance across calm air and both 0.10 m/s crosswinds. [First span search](trainer-span-search.md)

First practical target: **compare preliminary small-electric-aircraft takeoff designs within a documented range of conditions, with traceable inputs and an honest indication of uncertainty.** This is narrower than predicting every flight condition or establishing that an aircraft is safe to fly.

Three kinds of evidence must stay separate:

| Evidence | Question answered | Current position |
| --- | --- | --- |
| Numerical verification | Does the software solve its stated equations consistently? | 225 software checks pass, including exact browser replay exports, 2/2 full crosswind departures and 12/12 combined airborne recovery cases. Wider conditions, release integration and measured validation remain open. |
| Model validation | Do predictions match measurements of the corresponding physical system? | Separate airfoil measurements exist; no matched trainer flight-validation dataset |
| Use-specific acceptance | Is the observed error small enough for the decision being made? | No agreed trainer accuracy envelope or acceptance criteria yet |

Some limitations can be reduced with code. Others require geometry, material, propulsion or flight measurements. Adding degrees of freedom, a larger search or a more elaborate animation alone does not establish accuracy. “Model prediction” remains an appropriate label after improvements. “Global optimum” should only be used if a defensible mathematical guarantee exists for the stated problem.

## Register: the original five issues

| ID | Confirmed gap | Why it matters | Work and evidence needed to close the bounded milestone |
| --- | --- | --- | --- |
| **1 — first** | Forward/vertical motion and pitch only; display uses enlarged aircraft and offset lanes | Cannot calculate lateral drift, bank, heading change or coupled rotation. Display offsets cannot establish physical clearance | Add and verify full rigid-body motion, lateral aerodynamics, mass inertia, control response and ground contact; render the resulting pose. Provide true-scale inspection separately from labelled comparison offsets. See the dedicated plan |
| **2** | Search is limited to 27 predefined span/chord/motor combinations | The best checked design can miss useful designs between the samples; a winner for one day can be poor on another | Refine around promising designs, evaluate new geometry rather than scale old coefficients, add multi-start bounded optimization and scenario robustness. Publish search bounds, constraints, convergence and distance/energy/mass trade-offs. Claim best found, not automatically global best |
| **3** | Single assumed spar-bending check | Does not cover attachments, torsion, buckling, tail/fuselage/gear loads, fatigue or vibration-related failure | Start with a documented beam and load distribution, measured/material-source properties, deflection and torsion, then joints and other load paths. Compare with analytical references and suitable structural tests. Keep unassessed modes explicitly unassessed |
| **4** | Narrow operating conditions and no matched trainer measurements | A plausible run may be inaccurate because its inputs or missing effects dominate the result | Track the four work packages below; close each against a defined envelope and evidence, not one combined “realistic” switch |
| **5** | Airfoil comparison does not search or transfer designs to the wing/aircraft | A favorable section L/D cannot directly establish the best wing or complete aircraft | First add a constrained search of the existing library for a stated target and required lift. Carry selected geometry, conditions and provenance into a finite-wing calculation, then regenerate whole-aircraft data. Recheck trim, structure and mission performance after transfer |

The Problem 3 offline checkpoint now includes distributed spar loads for all nine trainer variants, wing twist for the winner, the bolted joint and a model of concentrated glue loads. The six accepted flight candidates kept their order. The critical 7/4 mm joint case reached 239.72 MPa against the 240 MPa reference on one mesh. Measured bond and mounting properties and full-airframe checks remain open as work proceeds to Problem 4. [Structural checkpoint](trainer-structural-checkpoint.md)

Item 4 is too broad for one implementation:

| Subtask | First bounded improvement | What remains separate |
| --- | --- | --- |
| **4a — air and wind** | Vector wind for item 1; then repeatable gust inputs and wind varying with position/height | Turbulence statistics, wind shear and humidity need explicit models and evidence. Temperature and pressure assumptions must be visible |
| **4b — runway and near-ground flight** | Ground contact and lateral friction for item 1; then runway slope, surface-specific rolling resistance and a tested ground-effect model | Wet/grass/rough runways and propwash should not be represented by arbitrary “difficulty” multipliers |
| **4c — propulsion and battery** | Select an identified propeller/motor/battery combination; use thrust/torque/power data across speed and RPM | Motor/ESC limits, voltage sag, state of charge, temperature, propwash and reaction torque need their own evidence. Propeller-only data does not validate the complete power system |
| **4d — measured validation** | Select a documented physical reference aircraft or component and matching operating conditions; separate calibration data from evaluation data | The current trainer is an illustrative design, so measurements from a different aircraft cannot validate it directly. Public datasets can support matched component/reference cases without owning hardware |

Problem 4 remains open. The 350 W nose-wheel trainer cleared the finite obstacle in eight calm-air replays. The advancing-flow variant also cleared with wind that varied with position and height and on ±0.5% grades, with an ideal brake hold on the uphill start. A steering taper let the 27°C, 450 m field case clear after its original run hit the yaw-rate limit. The measured propeller operating range covers only part of the replay, and the battery comparison uses assumed pack parameters. Matching trainer measurements remain unavailable. [Weather, runway and propulsion](trainer-problem-4-checkpoint.md) · [Tail and propwash checkpoint](trainer-installation-checkpoint.md)

### Problem 5 transfer checkpoint

Airfoil Lab can send E387, SD7037 or Clark-Y to Wing Fundamentals. The handoff carries the section identity. Wing Fundamentals uses its own angle, airspeed, planform and altitude to calculate Reynolds number and uses an effective angle that accounts for downwash. It looks up section lift and profile drag at that point and adds finite-span induced drag with an assumed efficiency of 0.85. The display uses the imported contour and withholds results outside the supported range. On import it can bring airspeed or angle into range while keeping the planform and altitude.

The remaining Problem 5 work is constrained airfoil search and transfer into the full aircraft model. The current wing estimate uses a mean chord and one effective angle, so checking spanwise loading and cross-lab model consistency remains part of Problem 9.

The legacy flight baseline keeps its frozen aircraft design and simulation files and its numerical comparisons. The Airfoil Lab and Wing Fundamentals use separate tests for their updated behavior.

## Additional gaps found in the implementation

| ID | Gap and code evidence | Practical consequence | Next treatment |
| --- | --- | --- | --- |
| **6 — mass and balance** | Payload is a point mass at the existing CG. Components supply pitch inertia, not a full spatial inertia description. Candidate battery position moves to preserve CG | Moving cargo forward, aft or sideways cannot change balance or rotational response; candidate inertias use simplified scaling | Required foundation for item 1: component dimensions/positions, full inertia tensor and documented assumptions. Later expose payload position and recompute CG, inertia, moments and balance limits |
| **7 — aerodynamic envelope** | Working angle limits are app policy, not measured stall. Low-speed Reynolds number is clamped to the grid; initial reverse flow uses a separate estimate. Pitch damping uses one nominal derivative | Rotation speed is not a measured stall-based operating speed. Larger disturbances may leave the model's reliable range | Define support by angle, sideslip, speed, flow scale, rates and controls. Log raw inputs and any fallback/clamping. Initially stop unsupported flight; add stall/separation and rate-dependent behavior only with appropriate data |
| **8 — control and dynamic stability** | Elevator has travel/rate limits, but uses a model-aware moment request; no aileron/rudder control. Static pitch and sampled directional checks do not demonstrate recovery over time | “Controlled takeoff” currently says little about realistic steering, actuator authority or whether a disturbance grows | Required for item 1: explicit controllers and actuator limits, control saturation reporting, perturbation/recovery tests and lateral stability checks. Distinguish controller performance from aircraft performance |
| **9 — wing model and cross-lab consistency** | Wing Fundamentals uses assumed profile drag/zero-lift angle and fixed span efficiency 0.85. Re is reported but does not change its coefficients. Airfoil uses fixed sea-level air; trainer allows actual temperature; Wing uses standard temperature at height | The tools cannot yet form one consistent engineering calculation, and Wing L/D is not measured-airfoil performance | Keep the simple teaching purpose clear. Before an engineering transfer in item 5, use shared atmosphere/units, selected section data and a suitable finite-wing solver; verify the resulting lift distribution and drag |
| **10 — uncertainty and robustness** | Trainer outputs are point estimates. Seven scenarios are demonstrations, not an uncertainty study. NeuralFoil confidence is a diagnostic, not an error probability | A 7% predicted improvement can be smaller than unknown model/input error; fixed green/amber margins are not confidence bounds | Sensitivity studies first; then distributions justified by evidence, repeatable sampling, interval results and ranking stability. Use “difference unresolved” when supported uncertainty overwhelms the apparent gain |
| **11 — numerical and reproducibility coverage** | Off-grid AeroSandbox comparisons and step-refinement tests cover selected cases. Replay linearly interpolates scalar fields. Exports lack a complete browser-solver version/integrator contract | Full 3D introduces frame/sign, angular interpolation, contact-event and replay risks not covered by today's tests | Add independent 3D reference trajectories, integration/event convergence, invalid-data checks, rotation-aware interpolation and deterministic seeds. Export solver/data/controller versions, time step, initial state and complete scenario inputs |
| **12 — mission definition** | The run stops when its tracked height reaches 15 m. Current distance scoring is not a complete swept-aircraft obstacle/contact or runway-containment check | The drawing should not be read as proof that every aircraft part clears an obstacle; it also says nothing about rejected takeoff or subsequent flight | In item 1 define the tracked point, ground datum, runway bounds and clearance rule. Add geometric contacts/clearance as needed for the stated mission. Aborted takeoff, landing, endurance and mission reserves are later, separately accepted capabilities |

These are model limitations and coverage gaps, not twelve newly reproduced software failures. Known teaching shortcuts are not made into validated engineering models merely by removing their labels.

## Order of work

Keep the user's main order **1 → 2 → 3 → 4 → 5**, while pulling in prerequisites rather than pretending the items are independent:

1. **Item 1:** implement the staged full-motion plan. Its minimum scope includes the required parts of 6, 7, 8, 11, 12 and vector wind/ground contact from 4. Establish the evidence and uncertainty tracking from 4d/10 now.
2. **Item 2:** broaden the search using the verified model and explicit provisional constraints. Re-run rankings whenever structural or propulsion models change. Early search improvements remain conditional on those models.
3. **Item 3:** improve structural analysis, revise feasibility checks and rerun all candidate comparisons. Do not preserve the old winning design by adjusting limits to make it pass.
4. **Item 4:** expand weather, surfaces and propulsion one package at a time, with measured validation alongside each package. Requirements that measurements cannot support stay open.
5. **Item 5:** connect section → finite wing → complete aircraft, resolving item 9 first. Recalculate the aircraft; do not copy Section L/D into a whole-aircraft result.

Each milestone needs a before/after benchmark, implemented scope, remaining exclusions, measured-reference status, acceptance results and updated story captions. An item can be **planned**, **implemented/unverified**, **numerically verified**, or **validated within a stated envelope**. These are different statuses. No elapsed deadline or nicer visualization closes a validation gap.

## Item 1 completion gate in simple language

The aircraft must be able to move sideways, bank and turn because calculated forces and moments cause it to—not because the animation applies a wind-dependent tilt. In calm symmetric conditions it must remain symmetric; when a known disturbance is applied, its motion must agree with reference calculations. Ground reactions, controls, wind-relative airspeed, displayed forces and exports must describe the same run. Real-size inspection must use physical geometry and positions without the comparison display's offsets.

See [the plan](flight-3d-dynamics-plan.md) for the six implementation stages and measurable checks. The model will still need matched measurements before its accuracy can support real-world operational decisions.

## Evidence inspected

Source line anchors refer to this audit checkpoint; follow named functions if later edits move them.

| Local source | Finding |
| --- | --- |
| [Flight physics](../dist/flight-physics.js) — `takeoff`, `flightForces`, `trim` | State at line 139; pitch inertia at 137; bounded grid at 149; nominal damping at 164; controller at 170; constant takeoff electrical power at 192 |
| [Trainer geometry](../simulation/aircraft_model.py) — `COMPONENTS`, `aircraft`, `metadata` | Component pitch inertias, elevator-only control surface, no spatial payload specification |
| [Candidate generation](../simulation/generate_designs.py) — `model_for`, `build` | Assumed tube at 68; nominal damping and four-angle directional check at 93–99 |
| [Design assessment](../dist/flight-designs.js) — `assessDesign`, `optimizeTrainer` | Simplified strength, static checks and exact ranking within a finite catalog |
| [Renderer](../dist/flight-3d.js) — `sampleFlight`, `createFlightScene` | Scalar interpolation; ±2.6 m display lanes, 2.5× aircraft, +0.5 m aircraft origin and +0.22 m path display offsets |
| [Wing physics](../dist/physics.js) — `calculate` | Assumed profile coefficients and fixed span efficiency |
| [Airfoil experiments](../dist/airfoil-experiments.js) — `conditions`, `buildCoachPrompt` | Fixed atmosphere and stated transition/geometry/confidence limitations |
| [Flight exports](../dist/flight.js) | JSON schema 2 and scalar trajectory CSV; record solver/controller/integrator identity in the next schema |

External references checked on 16 November 2026:

- [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox) and [rigid-body API](https://aerosandbox.readthedocs.io/en/master/autoapi/aerosandbox/dynamics/rigid_body/index.html): existing 3D dynamics support. Our pinned local 4.2.10 installation also contains `DynamicsRigidBody3DBodyEuler`; the public API page identifies itself as 4.2.6, so inspect the pinned source before implementation.
- [NASA 6DOF check cases](https://www.nasa.gov/centers-and-facilities/nesc/6dof-check-cases/): a source of independently specified dynamics verification cases. AeroLab has not run these cases and must not claim NASA verification.
- [UIUC propeller database](https://m-selig.ae.illinois.edu/props/propDB.html): measured small-UAV/model-aircraft propeller data for choosing a matching future component case. This is not a motor/ESC/battery validation dataset.
- [NeuralFoil repository](https://github.com/peterdsharpe/NeuralFoil): the learned model uses XFOIL-generated training data. Keep predicted sections and measured observations distinct.

## Deferred product work

Feather, thermals, water/solar missions and new aircraft cases are deferred. Private cloud saves for Aircraft Flight, a complete cloud-dataset archival workflow and verified on-device/cloud AI are useful product tasks, but do not improve flight physics by themselves. Existing static hosting and public-data preservation remain in place; this audit requires no paid backend or infrastructure change.

## Next-session prompt

> Start with `npm run dev` and open `/flight.html`. The three wind choices replay exact accepted solver poses. Rebuild browser trace files with `node scripts/export-trainer-view.mjs` after refreshing any of the source verification reports. The original simulator is at `/flight-design-lab.html`. For release, use the manifest-preserving Firebase workflow and validate both flight routes and the hosted airfoil data.
