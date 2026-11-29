# AeroLab from aerospace idea to aircraft design

## A visual development story

AeroLab started with an interest in aerospace engineering and a practical constraint: there was no aircraft hardware to work with. A virtual lab made it possible to explore the same kinds of questions through software. What makes a plane lift off? What changes on a hot day? And can a different design do better?

The result now spans three labs: aircraft takeoff, airfoil comparison and wing fundamentals. They share a dark air-traffic-control-inspired interface and two main workspaces. Getting here meant building the calculations, then repeatedly changing how people could see and understand them.

**Current checkpoint · 16 November 2026**  
Three labs · two workspaces · one ATC visual language  
Trainer: 27 designs · 7 condition tests · 43 checks passed at the latest feature verification

![Current dark Aircraft Flight console with condition sliders, original and optimized takeoff scores, runway grid and four labelled force arrows](assets/checkpoint-flight-atc.jpg)

*Current ATC checkpoint · Aircraft Flight. Read 50.6 m versus 46.9 m, then follow the blue original and green selected aircraft. The capture shows the selected aircraft at 3.0 s and 7.2 m height, in 15°C air at sea level with calm wind and no payload. The four labelled arrows explain the motion.*

> **The thread running through the project:** change something, see what happens, then understand why.

## 01 Choosing an aerospace project without hardware

The project began in the context of the Firebase AI Hybrid Hackathon. Aerospace was the personal interest; software simulation was the workable medium. OrbitLab and a virtual aerodynamics lab were considered, and the aerodynamics direction became the solo project.

That choice gave the project a concrete starting point: a small aircraft and a short flight. A takeoff has a clear beginning, a visible outcome and conditions that are easy to understand. Temperature, airfield elevation, wind and payload could become things to experiment with rather than background numbers.

**The decision:** start with a virtual aerodynamics lab, connect it to Firebase, and grow toward whole-aircraft experiments.

## 02 Starting with a wing

The first lab made lift and drag visible around a wing section. Controls changed angle, speed, wing area and altitude; the display returned forces and simple charts. It established the interaction pattern that stayed with the project: move a control, observe a response, compare it with a previous run.

![Earlier Wing fundamentals screen with wing shapes, airflow illustration, input sliders and lift and drag readings](assets/01-wing-fundamentals.jpg)

*Earlier iteration. Look left for the inputs, centre for the wing illustration, and below it for lift and drag. The streamlines were schematic, and the early section coefficients were illustrative.*

> **Look for the relationship:** doubling speed in that teaching model quadruples aerodynamic forces. The point is to connect a physical idea with a visible change.

A separate Airfoil lab later added NeuralFoil predictions and nearby measured reference points. That work made the distinction between a model prediction and measured evidence more explicit. Aircraft Flight would need the same clarity at a larger scale.

## 03 Moving from a wing to an aircraft

A wing can produce lift without an entire aircraft being able to fly steadily. The aircraft also needs a tail to balance pitching effects, enough motor power to overcome drag, and a consistent account of its mass and balance point.

This was the reason for bringing in [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox). The first whole-aircraft trainer included the wing, fuselage, horizontal and vertical tails, component masses, motor, battery, propeller and landing gear.

The first aircraft questions were deliberately narrow: **can it hold balanced flight, and how far does it travel before reaching 15 m above the runway?** “Balanced” means the forces and pitching moment can settle into steady flight.

![Earlier Aircraft Flight screen with balanced flight, takeoff distance, trajectory chart and optional cloud explanation](assets/02-first-aircraft-model.jpg)

*Earlier iteration. The upper card checks steady flight; the lower card follows takeoff. The coach is beside the calculated results. These archived figures describe that earlier version, not the current optimization benchmark.*

**How the pieces work together:** AeroSandbox generates aerodynamic data in Python → the browser calculates flight → the scene displays the calculated motion. Optional AI explains the supplied results after consent.

Firebase also solved an access problem. The private preview required ChatGPT sign-in, so the project moved to public Firebase Hosting. The existing Wing fundamentals notebook kept private per-user experiment data. Aircraft Flight currently keeps runs in memory and offers downloads; it does not yet save its designs to that notebook.

## 04 Making a result understandable at a glance

The first aircraft screen could calculate a flight, but understanding it required reading several values. The next request was direct: use feedback colors, reduce the text and make the next action clear.

The interface began answering the practical question beside the number: does this result meet the target, is the margin small, or does something need to change?

![Earlier takeoff result marked red because a 20 metre obstacle distance was insufficient](assets/03-color-feedback.jpg)

*Earlier iteration. The 20 m obstacle line appears before the path reaches 15 m height. The red distance and “30.5 m short” message turn the graph into a clear outcome.*

> **What changed:** a completed trajectory no longer had to look like a successful experiment. It could show exactly which requirement it missed.

The current guide uses **green for checks met, amber for a small margin, and red for a failed check**. Words and symbols accompany the colors. Green is a result within the model's checks, not a claim of real-world safety.

## 05 Putting the flight at the centre

The next requests changed the emphasis of the whole screen: add a 3D aircraft, make that view larger, and replace slow form interactions with simple sliders that update the flight immediately.

The scene became the main place to observe the experiment. A longer ground roll or a delayed climb could now be seen as movement. Playback and scrubbing made it possible to inspect a particular moment rather than infer everything from the final distance.

![Earlier large 3D takeoff scene comparing a pinned run with a warmer and heavier current run](assets/04-live-sliders.jpg)

*Earlier iteration. Look at the two aircraft at the same elapsed time. The left sliders show 30°C and an added 1 kg for the current run. The pinned-run comparison shown here was later replaced by the trainer's original-versus-optimized design comparison.*

**The interaction lesson:** testing needs to feel immediate. Technical details can remain available without competing with the flight itself.

The scene displays forward motion, height and pitch from the flight calculation. It is a 3D visualization of 2D dynamics, not a full roll-and-yaw flight simulator. Aircraft are enlarged for visibility; their paths preserve equal horizontal and vertical metre scales.

## 06 Showing why the aircraft moves

Seeing a different flight path answered “what changed?” The force arrows were added to help answer “why?”

![Earlier aircraft during climb with labelled lift drag thrust and weight arrows](assets/05-force-arrows.jpg)

*Earlier iteration. Read the arrow names as well as their colors. Their directions follow the airflow, aircraft nose and gravity; all four use the same force scale.*

| Visual cue | Plain meaning | What to watch |
| --- | --- | --- |
| 🔵 Lift | The aerodynamic force across the airflow | It changes with airflow, aircraft angle and wing design |
| 🟠 Drag | Air resistance | It opposes motion through the air |
| 🟢 Thrust | The propeller's push | It follows the nose and depends on available power and airflow |
| 🟣 Weight | Gravity pulling the aircraft down | Adding payload increases it |

The arrows come from the numerical model at the displayed pose. They are not decorative estimates. During ground roll, the runway also supplies support and friction, which are identified separately.

**A detail that matters:** arrow colors name forces. Aircraft colors identify designs. Result colors describe whether requirements are met. A green thrust arrow is not a “good” verdict.

## 07 Asking the lab to find a better trainer

Until this point, the lab mostly asked how one aircraft behaved under different conditions. The next milestone changed the question: **which design clears a 15 m obstacle in the shortest distance?**

AeroSandbox generated a library with three wingspans, three wing-width choices and three motor ratings: 27 designs in total. Tail sizing and component masses change with the design, and battery placement maintains balance. The browser then checks every candidate before selecting the shortest eligible takeoff.

The original and selected aircraft now appear together in the 3D view. This makes a design improvement visible while keeping the weather and payload equal.

| At the default conditions | Original | Selected design |
| --- | ---: | ---: |
| Distance to clear 15 m | 50.6 m | 46.9 m |
| Takeoff energy | 0.48 Wh | 0.54 Wh |
| Nominal wingspan | 1.8 m | 2.0 m |
| Motor input limit | 350 W | 450 W |

**About 7% less distance, with about 12% more takeoff energy.** The longer, narrower wing and stronger motor produce a shorter takeoff in this comparison. The battery capacity stays the same. “Better” has a specific meaning here: meeting the shorter-distance objective, not improving every metric.

The benchmark uses 15°C, sea level, calm wind, no payload, a 15 m/s steady-flight check and an obstacle 100 m away. These are model predictions. “Optimized” means best among the 27 checked designs under those conditions; it does not mean a globally optimal aircraft.

> **Two actions, two questions:** move a slider to test the current design. Press Optimize to search for a different design. The app keeps those actions separate so the comparison remains understandable.

## 08 Testing beyond the ideal day

A good default result was only the beginning. The next question was whether the same aircraft still worked when its operating conditions changed.

The seven-condition test checks the selected design without redesigning it between rows. Cooler air, heat, elevation, tailwind and payload become a compact set of experiments. Clicking a row replays that scenario.

![Earlier light-theme seven-condition results with five passing scenarios and two wing-strength failures](assets/condition-tests.jpg)

*Earlier trainer milestone, before the ATC redesign. Start with the green rows, then look at the two red payload rows. Both aircraft complete the calculated trajectories, but both fail the assumed wing-bending check at those loads.*

This produced one of the most useful lessons in the project: **an aircraft can reach the target in the animation and still fail a design requirement.** The app needs to show that distinction.

The strength model is deliberately simple. It checks an assumed wing spar against bending loads; it does not establish complete-aircraft structural safety. The red result is a reason to inspect or change the design, rather than a reason to hide the calculation.

## 09 Keeping the result honest and repeatable

The latest feature verification passed 43 automated tests; this documentation refresh does not change or revalidate the physics. They include force balance, mass and centre-of-gravity consistency, comparisons with direct AeroSandbox calculations, candidate selection, impossible targets and changes to the numerical time step. Source hashes and a saved benchmark make the result traceable.

That establishes numerical consistency within the implemented model. It does not replace wind-tunnel measurements or flight testing. The trainer still assumes steady aligned wind, a dry level runway and idealized propulsion; crosswinds, gusts, ground effect, structural flexibility and measured motor maps remain outside the current model.

AI has a bounded role: explaining the calculations after consent. The aircraft simulation and search do not depend on AI. The current Aircraft Flight work demonstrates Firebase hosting and optional cloud explanation; on-device/cloud hybrid inference has not been verified for this section.

## 10 Giving the three labs one visual language

Once the aircraft simulation worked, the next request was about how the whole product should feel: a dark, brutalist flight console inspired by an air traffic control system. The Aircraft Flight page became the first version of that direction. Airfoil Comparison and Wing Fundamentals then adopted the same design.

The change was practical as well as visual. Charcoal backgrounds push the scene forward. Square panels separate controls, results and explanations. Lime marks adjustable controls and the active workspace. Compact instrument labels leave more room for the simulation. The runway and airflow grids give the drawings a shared frame of reference.

**What stayed constant:** the redesign did not change the aerodynamic calculations, candidate library or benchmark. These are simulated readings, not live air-traffic data.

| Look for | What it tells you |
| --- | --- |
| Lime slider or selected tab | What you can adjust, or where you are |
| Blue lift and orange drag arrows | Which force is being shown |
| Green, amber or red result with a label | Checks met, a small margin, or a failed check |
| Dark grid and bright geometry | Where to look for the experiment's response |
| Model labels and expandable details | What the calculation represents and where its limits are |

Color still needs context. The blue original and green selected aircraft identify designs; the colored airfoil curves identify shapes. Neither is a quality ranking. The labels carry the meaning alongside the color.

## 11 Making the airfoil comparison's purpose clear

The consistent styling exposed another question: why did two labs show a wing shape, lift, drag and an L/D number? If the user had to study the navigation to understand the difference, the interface was asking too much.

![Current Airfoil Comparison console showing two workspaces, nested aerodynamics tools, E387 section forces and a short experiment suggestion](assets/checkpoint-airfoil-atc.jpg)

*Current ATC checkpoint · Airfoil Comparison. The highlighted Aerodynamics workspace contains both tools. E387 is selected at 4° and about 14.60 m/s, with a 0.20 m chord and Reynolds number 200,000. Blue and orange arrows show force directions; the coach suggests a next change. Evidence remains further down the page.*

Airfoil Comparison asks: **which cross-section gives the trade-off I want at these conditions?** It compares E387, SD7037 and Clark-Y with NeuralFoil predictions. It also provides separate wind-tunnel evidence to inspect. Its forces are reported per metre of section; **Section L/D** compares lift with section drag.

The former Evidence & Limits tab was removed. Evidence belongs in the same page, where the user can scroll to it after trying an experiment. The short guidance stays near the drawing, while the fuller explanation stays below.

This is a comparison tool. It does not automatically search for the best shape or pass the selected section into another lab.

## 12 Keeping wing fundamentals useful with fewer tabs

![Current Wing Fundamentals console with nested Simulation, Experiments and Model and assumptions views, simple controls and animated schematic flow](assets/checkpoint-wing-atc.jpg)

*Current ATC checkpoint · Wing Fundamentals. Read the compact Wing tools row: Simulation, Experiments, and Model & assumptions. The captured experiment uses mild camber, 5° and 60 m/s; its saved comparison baseline is 30 m/s. The moving streaks illustrate airflow rather than solve it.*

Wing Fundamentals asks: **what happens when the wing gets larger, longer, faster or more tilted?** Its teaching model includes the extra drag associated with a finite wing producing lift. That makes its **Wing L/D · estimate** a different quantity from Section L/D.

In the captured experiment, doubling speed from the 30 m/s baseline to 60 m/s produces four times the lift and drag while the estimated L/D stays the same. That is a useful cause-and-effect lesson in this simple model. The animation helps reveal the relationship; it does not make the model more accurate.

Experiments and Model & assumptions now sit inside Wing Fundamentals. They no longer compete with the main workspaces. The result is **two main destinations, with three distinct tools**:

| Tool | Question it answers | Useful next action |
| --- | --- | --- |
| Aircraft Flight | Can this complete trainer clear the obstacle, and which checked design does it sooner? | Change weather or payload; compare, then optimize |
| Aerodynamics → Airfoil Comparison | How do these section shapes differ in the same airflow? | Change angle; inspect Section L/D and measured evidence |
| Aerodynamics → Wing Fundamentals | How do size, span, speed and angle change a wing's forces? | Change one slider; compare with a baseline |

**Why keep both aerodynamics tools?** They answer different questions with different models. Grouping them removes navigation clutter while preserving those functions. Neither automatically maximizes L/D, and their L/D values should not be ranked against each other. They are not yet a connected section-to-wing-to-aircraft design pipeline.

## 13 Strengthening the trainer before Feather

The trainer milestone gives AeroLab a repeatable pattern: choose a mission, inspect a design, test it, compare it and understand its limits. The next decision was to address those limits before adding another aircraft. The [simulation audit](simulation-improvement-audit.md) records twelve areas to improve, starting with a [full-motion flight model](flight-3d-dynamics-plan.md).

The first objective is to make sideways motion, bank and heading respond to calculated forces, then verify that the scene faithfully shows the result. The first two implementation stages now preserve today's trainer as a frozen baseline and provide a separate full-motion engine. Its analytical and independent-reference checks pass. The next step gives the trainer a full resistance-to-rotation model, wing controls for banking, and a tail control for turning the nose. Those forces now feed the separate motion engine. A fresh check caught an interpolation error; a finer data grid fixed it without relaxing the threshold. The repository now passes 80 tests and 1,842 direct AeroSandbox comparisons. The public trainer still uses its original solver; low-speed behavior, wheel contact and controlled takeoff are next. The [stage 1C checkpoint](flight-motion-stage-1c.md) records the assumptions, narrow supported flight range and exact results.

Next came the runway. A parked trainer now rests on three calculated wheel reactions in the separate development bench. A small drop compresses the assumed gear and settles; a rolling trainer slows down; reversing a crosswind mirrors its sideways response. Airflow remains finite near rest and when it reverses. We tested airflow first, contact second, then both together: 109 tests pass. The low-speed model is still an approximation, and its differences from direct AeroSandbox are recorded openly. The [ground checkpoint](flight-motion-stage-1d-ground.md) sets the next work: calibration and remaining ground/actuator behavior before controlled takeoff. The screenshots still show the unchanged public app.

We then measured the gap between our assumed low-speed airflow and AeroSandbox. In the original 14 comparison conditions, the largest force difference fell from 3.06 N to 0.035 N after adding a low-Reynolds dataset. The gear now gets its stiffness and damping from explicit targets, with nine sensitivity scenarios instead of an unexplained fixed choice. A synthetic acceleration check reaches 8.5 m/s on its wheels. All 122 tests pass; the [calibration checkpoint](flight-motion-stage-1d-calibration.md) explains why that lets controller development begin without calling the test a real takeoff or measured validation.

Then the synthetic push became an explicit propulsion calculation. Throttle spools up, elevator moves at a finite rate, and the nose wheel leaves while the main wheels still carry weight. All three wheel gaps become positive around 2.54 seconds; the trainer continues upward to 0.5 m CG height. The [new diagnostic plot and checkpoint](flight-motion-stage-1d-takeoff.md) show that sequence from the actual computed trace. All 137 tests pass, including three integration step sizes and visible power-limit failures. This is the first bounded calm-air controller in the separate development model. The public screenshots still show the old solver, and at that checkpoint 15 m clearance and measured flight evidence remained future gates. Numerical agreement remains distinct from measured trainer accuracy.

The next question was simple: **is the entire aircraft above the line, or only its centre?** The separate controller now continues into a sustained climb. We track the lowest point of conservative bounds around the wings, tail, body, propeller and wheels. At about 12.44 seconds the whole envelope crosses the 15 m plane; only after another half-second does the replay show a green pass. The [new checkpoint, screenshot and plot](flight-motion-stage-1d-climb.md) show the actual calculation in a true-scale 3D development view. All 150 tests pass. This height-plane check still does not prove passage over a finite runway-end obstacle or agreement with a measured aircraft. The public simulation remains unchanged.

Then we replaced the height line with an obstacle that has real extent. **Can the wings miss its sides, and can the tail get past its far edge?** The new site check follows every conservative aircraft component between recorded poses, checks the full width against a departure corridor, and rejects a runway-end crossing while the aircraft is still too low. Four sliders now make those limits visible: moving the obstacle closer turns the same flight red; moving it beyond the recording stays amber, not green. The [finite-site checkpoint and actual screenshots](flight-motion-finite-site.md) record 172 passing tests. The controller and public app are unchanged; this is geometry acceptance of the calculated path, not an avoidance controller or measured flight evidence.

Next we asked whether the trainer could recover after a small nudge. We tested both directions of roll, pitch and yaw during climb, keeping the controller unchanged. **Five cases passed; positive roll did not.** Its roll reduced, but the coupled heading response took about 7.5 seconds to enter the final recovery band, beyond our five-second rule. Smaller integration steps confirmed that result. The [recovery plots and checkpoint](flight-motion-disturbance-recovery.md) show the failed case in red and expose the lateral displacement left behind. At that checkpoint, all 179 software checks passed, but that did not make all six aircraft recoveries acceptable. We investigated the lateral response before moving on.

Then we traced the slow heading recovery to the control calculation. It estimated rudder behavior from a positive one-degree movement and extended that estimate to negative movements, even though the aerodynamic model bends away from that straight line. Solving the actual aileron/rudder response fixes the mismatch. **Right roll now settles in 1.87 seconds, and all six cases pass the same limits.** The [before/after plots](flight-motion-lateral-recovery-fix.md) show the red failure becoming a green pass, while the sideways displacement remains visible. All 191 tests pass, the original takeoff history matches exactly, and the public simulator remains unchanged. The separate calm replay now uses the corrected model. Returning to the original path is a separate next decision; this fix does not erase the roughly 1.20 metres of sideways displacement.

Next we gave the trainer a destination for its sideways motion: the runway centreline. It now banks gently back toward the line and brakes before drifting through it. **All six disturbances pass both the original recovery rules and the new path checks.** Right roll finishes 3.56 centimetres from the line, compared with 1.43 metres before guidance; the [new plot and checkpoint](flight-motion-return-to-path.md) show position and sideways speed returning into green bands. All 199 tests pass, including exact preservation of takeoff and both old climb modes. The separate development replay is refreshed; wider conditions and measured validation remain ahead.

Then we asked the same controller to face a wind that does not stop. Six small steady-crosswind climb tests revealed a different limit: the aircraft stops drifting, but can remain beside the line. **Only the two 0.10 m/s cases pass; the four stronger cases fail the unchanged 10 cm path rule.** All flights still clear the site, and all 206 software tests pass. The [crosswind plot](flight-motion-steady-crosswind.md) makes the distinction visible: sideways speed enters green while position stays outside it. Calm flights remain exactly reproducible. The next objective is bounded compensation for persistent wind; this test does not claim crosswind takeoff or measured capability.

The steady-wind failure gave us a precise next step: let the controller remember the correction needed to hold the line. The new correction is capped, changes gradually, and stops building when steering is limited. **All six crosswinds now pass, with final offsets below half a centimetre; all six calm disturbance cases still pass the same rules.** The [before/after plot](flight-motion-wind-compensation.md) shows the correction remaining as the position error approaches zero. All 213 tests pass, and the previous controller is preserved for exact comparisons. The new airborne controller changes the response, so it gets a new version and its own calm reference. Crosswind takeoff and mixed wind/disturbance tests remain ahead.

The next question combined the two challenges: could the trainer recover from a push while the side wind continued? We ran roll, pitch and yaw in both directions, with a small wind from either side. **All twelve cases pass without retuning the controller.** The [recovery plots](flight-motion-combined-recovery.md) separate returning to the expected flight from returning to the runway centreline. A brief crossing does not count: the aircraft must settle and stay within the limits. The largest final offset is 3.88 cm at the standard step. Finer time steps also pass, although yaw takes up to 4.76 seconds against a five-second limit. All 219 software tests pass. The next challenge moves the crosswind earlier, onto the runway during acceleration, rotation and liftoff.

Feather remains a deferred aircraft case, with a different goal: **lose altitude as slowly as possible with the motor off.**

That requires new glide physics and a separate aircraft model. The existing full-power takeoff calculation cannot simply be relabelled as gliding. The first sensible scope is still-air glide from a shared starting height; thermals and powered launch can follow later.

The checkpoint is clear: all three labs share the ATC design, the navigation separates their purposes, and the trainer comparisons and condition tests work. The active next step is improving the current simulation systematically. Feather follows after the agreed foundations and evidence are in place.

## Continue from this checkpoint

- [Open the live Aircraft Flight lab](https://virtual-aerospace-lab-f22bb.web.app/flight.html).
- [Open Airfoil Comparison](https://virtual-aerospace-lab-f22bb.web.app/airfoils.html) or [Wing Fundamentals](https://virtual-aerospace-lab-f22bb.web.app/).
- [Read the console design decisions](console-design.md) for visual rules and navigation.
- [Track the simulation gaps](simulation-improvement-audit.md) and [start item 1](flight-3d-dynamics-plan.md) before adding Feather.
- [Read the detailed guide](aircraft-flight.md) for controls, assumptions and verification.
- [Use the development handoff](aircraft-flight-continuation.md) for setup, source locations, publishing and the Feather plan.
- [Inspect the benchmark](aircraft-flight-benchmark.json) for exact numbers and source hashes.
- [Adapt the shorter post draft](aircraft-flight-post-draft.md) for a later update.
- Inspect the upstream [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox) and [Feather](https://github.com/peterdsharpe/Feather-RC-Glider) repositories.

*Earlier screenshots preserve the actual development sequence. The three Current ATC checkpoint images were freshly captured from the public Firebase app on 16 November 2026 after navigation was simplified. Captures are unaltered; conditions and image provenance are recorded in [the asset notes](assets/README.md). The documentation refresh does not publish a new app release.*
