# AeroLab Aircraft Flight Guide

Updated 17 November 2026. The main flight view replays the full 3D trainer in calm air and two small steady crosswinds. [Aircraft Flight](https://virtual-aerospace-lab-f22bb.web.app/flight.html)

The design lab described below is a trainer-design experiment: choose conditions, compare the original aircraft with a selected design, and see whether both meet the mission. The goal is **the shortest horizontal distance from motor start to clearing a 15 m obstacle**, while meeting the implemented design and flight checks.

[Open Design & weather lab](https://virtual-aerospace-lab-f22bb.web.app/flight-design-lab.html) · [Continue development](aircraft-flight-continuation.md) · [Post draft](aircraft-flight-post-draft.md) · [Recorded benchmark](aircraft-flight-benchmark.json)

For the illustrated journey and the decisions behind the interface, start with the [visual development story](aircraft-flight-story.html), also available as [editable Markdown](aircraft-flight-story.md).

## Current milestone

| Implemented | What it does |
| --- | --- |
| Trainer optimization | Searches 27 predefined aircraft designs and chooses the shortest eligible takeoff |
| Original versus optimized | Replays both aircraft at the same elapsed time, using each design's geometry and flight results |
| View selector | Shows both designs, original only, or optimized only |
| Live conditions | Temperature, elevation, aligned wind, payload and obstacle-distance sliders update both runs |
| Force arrows | Shows lift, drag, thrust and weight for the selected aircraft; Original only shows the original's forces |
| Seven condition tests | Tests the same two designs across several days and loads; each row can be replayed |
| Results and exports | Shows distance, final climb rate, takeoff energy and design changes; exports JSON and trajectory CSV |
| Optional AI coach | Explains supplied calculated results through Firebase AI Logic after consent |
| Feather entry | Disabled placeholder for the next aircraft case; no Feather simulation yet |

Moving a slider **tests the current design**. Pressing **Optimize for these conditions** searches for a different design. Keeping these separate lets the user see whether an improvement survives changing conditions.

## Try the lab

1. Open Aircraft Flight. It automatically searches the trainer library at the default conditions.
2. Use Play or the time slider to compare both aircraft. Drag the scene to orbit; choose Whole flight to inspect the complete paths.
3. Add payload or a tailwind. Both aircraft recalculate under identical conditions, while the selected design stays fixed.
4. Press Optimize to redesign for those conditions. The comparison table shows what changed.
5. Press Test 7 conditions. Select a result row to replay it. Subsequent slider or design changes mark the old test table stale.
6. Download the JSON report to keep both models, current results, search evaluations and condition tests. CSV exports the selected design's trajectory.

Runs live in browser memory until downloaded. Aircraft Flight does not yet save its designs or runs to Firestore. The existing Wing fundamentals notebook has its own private cloud saves.

## Read the controls and feedback

| Control | Meaning and current UI range |
| --- | --- |
| Temperature | Actual airfield temperature, −10 to 40°C |
| Altitude | Airfield elevation above sea level, 0 to 3,000 m; not the aircraft's height above the runway |
| Wind | Steady wind along the runway, −6 to +8 m/s; positive is headwind, negative is tailwind |
| Payload | Extra mass at the aircraft's balance point, 0 to 1.2 kg |
| Obstacle distance | Horizontal distance to the 15 m obstacle, 20 to 500 m in the slider; solver input supports up to 1,000 m |
| Level-flight airspeed | 8 to 30 m/s under More settings; used for the separate steady-flight check, not the takeoff speed command |

**Green** means every implemented check passes with the displayed margins. **Amber** means all checks pass, but obstacle-distance reserve or wing-strength reserve is below 15%, or steady-flight motor input exceeds 85% of its limit. **Red** means at least one check fails; its name and explanation identify the reason. These colors describe model checks, not aircraft certification or real-world safety.

Aircraft identity has separate colors: blue is original and green is selected. Force arrows use blue for lift, orange for drag, green for thrust and purple for weight. Aircraft identity and arrow colors do not indicate pass/fail.

## The aircraft and the search

The original AeroLab trainer has a nominal 1.8 m span, approximately 0.541 m² wing area, 2.2 kg empty mass, 350 W motor input limit, 74 Wh battery and a 12-inch ideal propeller. It includes a fuselage, wing, horizontal and vertical tails, landing gear and component masses. The NACA 2412 wing is mounted 2° above the body; the tails use NACA 0012. This is AeroLab's illustrative geometry, not Feather or a measured production aircraft.

| Search choice | Values |
| --- | --- |
| Nominal wingspan | 1.6, 1.8 or 2.0 m |
| Wing chord multiplier | 0.9, 1.0 or 1.1 times the original wing width |
| Motor input limit | 300, 350 or 450 W |

Three choices in each category produce 27 designs. Tail area follows wing sizing; wing, tail and motor masses change. The same battery is repositioned inside the fuselage to preserve the original balance point. Battery capacity and propeller diameter stay fixed.

Each of the nine geometries has its own aerodynamic grid. Motor variants of a geometry share that grid because battery repositioning keeps the aerodynamic moment reference at the same centre of gravity. The search does not simply multiply the original aircraft's lift and drag by a guessed improvement factor.

The browser evaluates every candidate. Among designs passing all checks, it ranks distance first, then takeoff energy for an exact distance tie, then design ID for a deterministic tie. If none fit the obstacle distance, it can show the shortest attempt meeting the other checks, clearly marked as unsuccessful. If none meet the other checks, it falls back to the original and reports failure.

**“Optimized” means best among these 27 designs for the selected conditions.** This milestone does not run a continuous `asb.Opti` search, optimize the takeoff controller, minimize energy, or optimize against all seven scenarios simultaneously.

## Model checks in simple terms

| Check | What must be true |
| --- | --- |
| Balanced flight | Lift, thrust, drag, weight and pitching moment can balance at the chosen level-flight speed, within motor power |
| Wing strength | The assumed wing spar passes a simplified bending calculation at 3.8 times aircraft weight |
| Stability and balance | Static pitch margin is at least 5% at level/climb trim; sampled directional stability is positive; battery placement is within bounds |
| Controlled takeoff | The model completes ground roll, rotation and climb without exceeding its supported limits |
| Obstacle clearance | Height reaches 15 m within the available horizontal distance |

“Trim” means a steady flight condition that does not accelerate or pitch. “Static pitch margin” describes the model's initial tendency to oppose a small pitch disturbance, not proof that all motion settles down. Directional stability concerns the initial response to a small sideways airflow disturbance; actual sideways flight is not simulated here.

The strength calculation assumes a 14 mm outer / 12 mm inner diameter carbon tube, density 1,500 kg/m³, 200 MPa allowable stress and uniform half-wing loading. Those are design assumptions. Joints, buckling, twisting, fatigue and flutter are not checked. A completed takeoff can therefore still appear red for wing strength.

## How the simulation works

1. **Python generates aerodynamic data.** AeroSandbox 4.2.10 AeroBuildup calculates whole-aircraft lift, drag and pitching moment. NeuralFoil 0.3.3 is part of the pinned environment. Each grid covers 11 flow scales, 45 aircraft angles and 21 elevator positions: 10,395 points per geometry.
2. **The browser fills the gaps between those points.** It interpolates in logarithmic Reynolds number and linear angle/elevator coordinates. Reynolds number represents airflow scale and viscosity effects.
3. **The flight solver calculates motion.** Air density and viscosity follow elevation and actual temperature. The solver balances steady flight, estimates propeller thrust from available power, and integrates ground roll, nose rotation and climb.
4. **The search checks each design.** A Web Worker performs the search and condition tests without blocking the main interface.
5. **The 3D view displays the results.** It reads calculated position and pitch. AI does not supply aerodynamic coefficients, choose the winner or invent trajectory values.

Trainer design runs use 0.01 s integration steps and interpolate the last step to the exact 15 m crossing. The general takeoff function still defaults to 0.02 s when called without options. Rotation starts at 1.15 times the model's minimum balanced speed; the controller targets 1.30 times that speed in climb. The working angle policy is −6° to 12°, with elevator travel bounded to ±25°. These are model limits, not measured stall boundaries.

The renderer uses Canvas perspective projection and depth-sorted meshes. It is a **3D view of 2D flight dynamics**: forward/vertical motion and pitch. Aircraft meshes are enlarged 2.5× and separated into visual lanes for readability. Path distance and height retain equal metre scales. Both runs use the same replay clock; a finished or failed run holds its last pose. Force arrows share a fixed scale of 0.18 scene metres per newton, subject to perspective. Ground support and friction are noted separately.

## Reproduced results

These are model predictions reproduced on 16 November 2026 by [the benchmark script](../scripts/document-flight.mjs). Conditions: 15°C, sea level, calm wind, no payload, 15 m/s level-flight speed and an obstacle 100 m away. All 27 designs pass at these conditions. The selected candidate is `s2.0-c0.9-p450`.

| Quantity | Original | Selected |
| --- | ---: | ---: |
| Nominal span | 1.8 m | 2.0 m |
| Wing area rounded | 0.541 m² | 0.541 m² |
| Empty mass rounded | 2.20 kg | 2.25 kg |
| Motor input limit | 350 W | 450 W |
| Distance to clear 15 m | 50.6 m | 46.9 m |
| Takeoff energy | 0.48 Wh | 0.54 Wh |
| Final climb rate rounded | 5.5 m/s | 6.2 m/s |

The selected wing is longer and narrower, with approximately the same area. Distance improves by about 7%, while takeoff energy increases by about 12%. This is a shorter-takeoff result, not an energy-efficiency improvement. Final climb rate is calculated over roughly the last second of the trajectory.

The following table keeps that selected design fixed. Unlisted inputs retain the default values above.

| Condition change | Original distance | Selected distance | Overall result for both |
| --- | ---: | ---: | --- |
| None | 50.6 m | 46.9 m | Pass |
| 5°C | 50.0 m | 46.4 m | Pass |
| 40°C | 52.0 m | 48.7 m | Pass |
| Elevation 2,500 m | 56.9 m | 53.1 m | Pass |
| Tailwind 4 m/s | 71.0 m | 65.1 m | Pass |
| Payload 1.2 kg | 70.6 m | 64.2 m | Fail wing bending check |
| 40°C, 2,500 m, payload 1.2 kg | 97.2 m | 79.2 m | Fail wing bending check |

All displayed distances in this table come from completed trajectories. The final two rows fail because of the design check, despite completing the trajectory. The UI condition sweep uses the sliders' values when the test starts, so other starting inputs will produce different results.

## Verification and limits

The hosted trainer passed all three takeoff replays in calm air and 0.10 m/s crosswinds. All 225 software tests passed. [Crosswind takeoff checkpoint](flight-crosswind-takeoff.md)

The original repository suite contains **43 tests**, including seven trainer-design tests. It checks source hashes, original-model preservation, component mass and balance, direct AeroSandbox comparisons between grid points, constrained winner selection, impossible targets, fixed-design scenario tests and integration-step refinement. Candidate checks use two independent off-grid points per geometry; these are numerical comparisons, not measured aerodynamic validation. Halving the design-run time step to 0.005 s changes clearance distance by less than 1% in the tested cases.

Browser checks completed during implementation covered automatic optimization, live sliders, view switching, force readings, test-row replay, redesign after increased payload, impossible-distance feedback, stale results and mobile horizontal overflow. The published Firebase app also completed its default search and condition sweep. On-device AI inference has not been verified for this section.

The model assumes a dry level paved runway, steady runway-aligned wind and an idealized propeller with fixed efficiency factors. It omits crosswind, gusts, humidity, ground effect, propwash, measured motor/propeller maps, structural flexibility and full roll/yaw dynamics. Payload is a point mass at the existing centre of gravity. The atmosphere stays constant during the short climb. Water operations, thermals, solar collection and day/night battery missions are not implemented.

## Firebase and source references

Firebase Hosting serves the static app and generated aircraft data. No paid Python service is needed for this milestone. The optional coach sends the calculated run summary to Firebase AI Logic after consent; the flight calculations do not depend on AI availability. Do not describe this as demonstrated on-device/cloud hybrid inference for Aircraft Flight.

| Source | Role |
| --- | --- |
| [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox) | Upstream aerodynamic library |
| [Whole-aircraft chapter](https://peterdsharpe.github.io/AeroSandbox/06-aircraft-aerodynamics.html) and [chapter source](https://github.com/peterdsharpe/AeroSandbox/blob/master/docs/book/06-aircraft-aerodynamics.qmd) | Method and example reference |
| [Original trainer model](../simulation/aircraft_model.py) | Geometry, masses and propulsion assumptions |
| [Design generator](../simulation/generate_designs.py) | Candidate geometry, masses, stability samples and aerodynamic grids |
| [Flight solver](../dist/flight-physics.js) | Atmosphere, trim, propulsion, takeoff and forces |
| [Design search](../dist/flight-designs.js) | Eligibility, ranking and seven condition tests |
| [3D renderer](../dist/flight-3d.js) | Perspective view, replay and force arrows |
| [Benchmark JSON](aircraft-flight-benchmark.json) | Full numerical snapshot and source hashes |

