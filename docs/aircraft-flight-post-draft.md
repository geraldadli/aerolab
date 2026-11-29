# AeroLab post draft — three labs, one flight console

Prepared at the 16 November 2026 ATC/navigation checkpoint. This is a draft for a later post, not a published announcement. The [longer visual story](aircraft-flight-story.html) preserves how the project evolved.

## Suggested post

I started AeroLab because I wanted to explore aerospace engineering without aircraft hardware. The latest step is making the experiments easier to see and understand.

All three labs now share a dark ATC-inspired console: large visualizations, simple sliders, labelled force arrows and color-coded feedback. The navigation is smaller too—Aircraft Flight and Aerodynamics—with the two aerodynamics tools grouped together.

Each tool answers a different question:

- **Aircraft Flight:** how does a complete trainer take off when temperature, altitude, wind or payload changes?
- **Airfoil Comparison:** how do three cross-section shapes compare in the same airflow?
- **Wing Fundamentals:** how do wing size, span, speed and angle change lift and drag?

The trainer compares the original aircraft with the best eligible design among 27 checked candidates. At the default conditions, the selected design clears 15 m after **46.9 m**, versus **50.6 m** for the original—about **7% less distance**, using about **12% more takeoff energy**. The trade-off stays visible.

Airfoil evidence is available by scrolling. Wing experiments and model assumptions now sit inside that tool. Similar drawings no longer have to mean confusing navigation.

AeroSandbox supplies the trainer's aerodynamic data; Firebase hosts the app. Optional AI explains calculated results. The physics determines the numbers.

These are models for exploration, not flight-tested performance. Before adding Feather, I’m strengthening the existing simulation. The current trainer now has a frozen regression baseline, and a separate full-motion engine passes analytical and independent-reference tests. A separate trainer model now adds full rotational mass properties, banking controls and a rudder, with 1,842 direct AeroSandbox comparisons passing. The separate development bench now also handles low-speed airflow and compliant wheel contact: parking, settling, unpowered rolling and mirrored crosswind response pass their checks. The new low-Reynolds data now passes 1,512 direct AeroSandbox checks, and the gear uses explicit compression/damping targets with sensitivity tests. The suite has grown to 219 passing software tests. The separate 3D controller now accelerates, rotates, sustains a climb and raises its entire conservative envelope above a 15 m plane. It holds clearance for half a second before passing. A true-scale development replay makes the distinction visible: the CG can be above the line while part of the aircraft is still below it. Three airborne step sizes agree within fixed tolerances. The next step now checks finite obstacles and the full aircraft width against a declared runway/departure corridor. Four site sliders expose failures without changing the recorded flight; the whole aircraft passes the default obstacle by 12.79 seconds. Unresolved or unfinished checks never turn green. These conservative geometry checks remain separate from measured flight performance or runway certification; the live trainer still uses its original solver.

[Try AeroLab](https://virtual-aerospace-lab-f22bb.web.app/flight.html) · [AeroSandbox source](https://github.com/peterdsharpe/AeroSandbox) · [NeuralFoil source](https://github.com/peterdsharpe/NeuralFoil)

## Three-image carousel

Use these fresh, unaltered captures in this order. Each image also has a detailed caption in the story.

| Image | Caption ready to adapt | Visual cue |
| --- | --- | --- |
| [Aircraft Flight](assets/checkpoint-flight-atc.jpg) | One set of conditions. Two trainer designs. Watch the takeoff, then read the trade-off. | 50.6 m / 46.9 m cards, weather sliders and four labelled forces |
| [Airfoil Comparison](assets/checkpoint-airfoil-atc.jpg) | Compare the cross-section before choosing the shape. Predictions and measured evidence stay distinct. | Selected E387, lift/drag arrows, short guidance and nested Aerodynamics tools |
| [Wing Fundamentals](assets/checkpoint-wing-atc.jpg) | Change one thing and learn why. Explore the wing, then open experiments or assumptions when needed. | 60 m/s slider, schematic flow and the compact Wing tools row |

For a short video: show the two trainer scorecards → move one condition slider → switch to Aerodynamics and change airfoil angle → open Wing Fundamentals and change speed → briefly open Model & assumptions. Keep each clip focused on one action. Do not present a changed-condition run with the default benchmark caption.

## Keep these claims precise

| Use | Avoid |
| --- | --- |
| ATC-inspired visual design | Real air-traffic monitoring or live aircraft telemetry |
| Best eligible trainer among 27 predefined designs | Globally optimal aircraft |
| About 7% shorter modelled distance at the default conditions | 7% more efficient in every condition |
| Section comparison and a separate finite-wing teaching model | Comparing their L/D numbers as if they describe the same object |
| 3D view of 2D flight dynamics; schematic wing animation | Full six-axis simulation, CFD, or flight-test validation |
| Firebase hosting and optional cloud explanation | Verified hybrid on-device/cloud inference in Aircraft Flight |
| Feather is planned | Feather is already implemented |
| A separate full-motion engine and bounded trainer model are numerically verified; ground handling and integration are next | The live trainer already simulates roll, yaw and crosswind |

The [simulation improvement register](simulation-improvement-audit.md) is now the active development backlog; [item 1](flight-3d-dynamics-plan.md) comes before Feather.

The default benchmark uses 15°C, sea level, calm wind, zero payload, a 15 m/s steady-flight check and an obstacle 100 m away. Exact takeoff energies are approximately 0.480 and 0.539 Wh; rounded cards show 0.48 and 0.54 Wh. See the [benchmark](aircraft-flight-benchmark.json), [guide](aircraft-flight.md) and [continuation checkpoint](aircraft-flight-continuation.md). Upstream links identify the libraries' repositories, not a public AeroLab repository.

## Latest recovery finding

Six small disturbances, one useful failure. Pitch and yaw recover in both directions; roll recovers in one direction, while positive roll takes about 7.5 seconds to settle against a five-second limit. Three integration steps keep the same pass/fail result. The aircraft still clears the declared site, but slow recovery and retained lateral drift deserve their own fixes. We kept the controller and acceptance limits unchanged so this result remains visible. [Plots and full checkpoint](flight-motion-disturbance-recovery.md).

## Follow-up: fixing the right-roll response

The useful failure led us to a specific error: the controller used a straight-line estimate for a nonlinear rudder response. We corrected how aileron and rudder positions are calculated, keeping the gains and recovery rules unchanged. Right-roll settling fell from 7.51 seconds to 1.87 seconds. All six disturbances and 191 software tests now pass. The before/after plot still shows the sideways offset: recovering the heading does not return the aircraft to its original path. [Correction and evidence](flight-motion-lateral-recovery-fix.md). The corrected model remains in the development bench; the public simulator is unchanged.

## Follow-up: coming back to the line

Next we gave the trainer a destination for its sideways motion: the runway centreline. It now banks gently back toward the line and brakes before drifting through it. **All six disturbances pass both the original recovery rules and the new path checks.** Right roll finishes 3.56 centimetres from the line, compared with 1.43 metres before guidance; the [new plot and checkpoint](flight-motion-return-to-path.md) show position and sideways speed returning into green bands. All 199 tests pass, including exact preservation of takeoff and both old climb modes. The separate development replay is refreshed; wider conditions and measured validation remain ahead.

## Follow-up: a wind that keeps pushing

Then we asked the same controller to face a wind that does not stop. Six small steady-crosswind climb tests revealed a different limit: the aircraft stops drifting, but can remain beside the line. **Only the two 0.10 m/s cases pass; the four stronger cases fail the unchanged 10 cm path rule.** All flights still clear the site, and all 206 software tests pass. The [crosswind plot](flight-motion-steady-crosswind.md) makes the distinction visible: sideways speed enters green while position stays outside it. Calm flights remain exactly reproducible. The next objective is bounded compensation for persistent wind; this test does not claim crosswind takeoff or measured capability.

## Follow-up: holding the correction

The steady-wind failure gave us a precise next step: let the controller remember the correction needed to hold the line. The new correction is capped, changes gradually, and stops building when steering is limited. **All six crosswinds now pass, with final offsets below half a centimetre; all six calm disturbance cases still pass the same rules.** The [before/after plot](flight-motion-wind-compensation.md) shows the correction remaining as the position error approaches zero. All 213 tests pass, and the previous controller is preserved for exact comparisons. The new airborne controller changes the response, so it gets a new version and its own calm reference. Crosswind takeoff and mixed wind/disturbance tests remain ahead.

## Follow-up: recovery while the wind continues

The next question combined the two challenges: could the trainer recover from a push while the side wind continued? We ran roll, pitch and yaw in both directions, with a small wind from either side. **All twelve cases pass without retuning the controller.** The [recovery plots](flight-motion-combined-recovery.md) separate returning to the expected flight from returning to the runway centreline. A brief crossing does not count: the aircraft must settle and stay within the limits. The largest final offset is 3.88 cm at the standard step. Finer time steps also pass, although yaw takes up to 4.76 seconds against a five-second limit. All 219 software tests pass. The next challenge moves the crosswind earlier, onto the runway during acceleration, rotation and liftoff.
