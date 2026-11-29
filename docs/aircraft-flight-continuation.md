# AeroLab Aircraft Flight Development Handoff

**26 November 2026 update.** The hosted demo was rehearsed ahead of the **29 November** ready-by date and **30 November** project deadline. Start with the [demo sequence and SD7037 wind-tunnel comparison](trainer-sd7037-stall-evidence.md). All six offline payload departures reproduced their prior results. Whole-aircraft stall behavior and matched trainer hardware measurements remain open.

Checkpoint: 16 November 2026. The trainer milestone, shared ATC design and two-workspace navigation are implemented and published. Start with the [Aircraft Flight guide](aircraft-flight.md) for behavior, results and assumptions. This handoff records how to resume work without rebuilding the finished feature.

The [visual development story](aircraft-flight-story.html) explains the earlier decisions using actual screenshots. Edit `docs/aircraft-flight-story.md`, retain image provenance in captions, then run `python scripts/render-flight-story.py` to rebuild the HTML reading edition. That optional documentation script uses the Python `markdown` package. Screenshots are embedded in HTML for offline reading and retained separately under `docs/assets/` for reuse. Technical companion links use the files in this documentation folder.

## Current state

- Live page: https://virtual-aerospace-lab-f22bb.web.app/flight.html
- Firebase project: `virtual-aerospace-lab-f22bb`. Keep the existing Spark plan; no paid upgrade or Python backend has been set up.
- Last recorded feature Hosting version: `467c8449e1019f6b`. The release preserved all 17 existing cloud airfoil data/source files. Check the live manifest before any subsequent release.
- Source root: the AeroLab repository checkout.
- Workspace archive: `outputs/aerolab-source.zip`, one directory above the source root. It contains local source and documentation, not a complete cloud-airfoil dataset or private notebook backup.
- Working-tree edits and untracked files contain the feature. The last Git commit predates the trainer milestone; do not use that commit alone as the checkpoint or discard working-tree changes.
- Feather is only a disabled case entry and UI option. It has not been imported or simulated.

## ATC console design checkpoint

The Aircraft Flight page now uses a dark brutalist ATC-inspired console: square panels, lime controls, blue original / green optimized aircraft, and green / amber / red result feedback. The 3D scene uses a dark runway survey grid, bright flight paths and force arrows, and height / airspeed / playback-time readouts. These values come from the calculated trajectory, not live sensors.

Appearance lives in `dist/flight.css`, `dist/flight.html`, the renderer palette/HUD in `dist/flight-3d.js`, and the chart/plan colors in `dist/flight.js`. Physics and candidate grids are unchanged. The shared theme has since been extended to Airfoil Lab and Wing Fundamentals through `dist/console.css`. Flight retains its page-specific overrides. The design lab and the new trainer share service-worker cache `aerolab-v12`. Playback progress now tracks the actual scrub position; the force legend identifies the visible design.

Validation: 43 existing tests passed; desktop (1440 px) and mobile (390 px) layouts inspected; no mobile horizontal overflow; condition sliders, overload feedback, optimization, seven-condition tests, view switching, force toggle and playback checked in the browser. Those checks belong to the latest feature verification. This documentation-only refresh captured all three live labs and rebuilt the story; it did not rerun the physics suite or publish another Hosting version. Earlier story screenshots remain labelled as historical.

## Story and navigation checkpoint

The current story includes the ATC redesign, the reason for simplifying navigation, and the different purposes of all three labs. The [post draft](aircraft-flight-post-draft.md) contains a three-image carousel with captions. Fresh screenshots: [Aircraft Flight](assets/checkpoint-flight-atc.jpg), [Airfoil Comparison](assets/checkpoint-airfoil-atc.jpg), [Wing Fundamentals](assets/checkpoint-wing-atc.jpg). See [asset provenance](assets/README.md) for their conditions.

| Workspace / tool | Current behavior to preserve |
| --- | --- |
| Aircraft Flight (`/flight.html`) | True-scale 3D trainer replay in calm air and 0.10 m/s crosswinds |
| Design & weather lab (`/flight-design-lab.html`) | Original-versus-selected trainer, condition sliders, force arrows, optimization and seven-condition sweep |
| Aerodynamics → Airfoil Comparison (`/airfoils.html`) | Three real section shapes, NeuralFoil predictions, separate measured evidence below; no Evidence & Limits top tab |
| Aerodynamics → Wing Fundamentals (`/`) | Illustrative finite-wing model; local Simulation, Experiments and Model & assumptions views |

Section L/D and Wing L/D · estimate intentionally have different labels. Neither tool automatically optimizes L/D. Selecting an airfoil does not feed the wing model or trainer. Animation is schematic; keep this visible. The Wing screenshot retains the existing 60 m/s experiment and 30 m/s baseline, rather than overwriting saved work.

Shared styling lives in `dist/console.css`. Navigation markup is in `dist/flight.html`, `dist/airfoils.html` and `dist/index.html`. Wing view switching in `dist/app.js` scopes active state to `.wing-tools [data-view]`, leaving Aerodynamics selected. The Airfoil UI/labels live in `dist/airfoils.js`; Wing teaching calculations are in `dist/physics.js`. Do not merge these models just because their controls look similar.

To refresh this documentation: capture the public pages, add new files under `docs/assets/` without replacing historical captures, record the conditions, edit the story/post/handoff, then run `python scripts/render-flight-story.py`. Inspect the HTML, including enlarged screenshots. Refresh `outputs/aerolab-source.zip` with the packaging command below. The separate `outputs/aerolab-story-post-kit.zip` contains this documentation and its assets for sharing; it is not an app backup.

## Start locally

Use Node 20 or newer. From the source root:

```powershell
npm test
$env:PORT = '4182'
npm start
```

Open `http://127.0.0.1:4182/flight.html`. The server has no build step. An unused port avoids loading an older local server or cached page. Stop this owned server after testing. Python is not required to use the included grids.

To regenerate aircraft data, use the pinned Python environment. The existing workspace environment is `../../work/aerosandbox-env/Scripts/python.exe` relative to the source root. For a fresh environment:

```powershell
python -m venv .venv
.venv/Scripts/python.exe -m pip install -r simulation/requirements-lock.txt
.venv/Scripts/python.exe simulation/generate_aircraft.py
.venv/Scripts/python.exe simulation/reference_cases.py
.venv/Scripts/python.exe simulation/generate_designs.py
Copy-Item -LiteralPath simulation/aircraft_model.py -Destination dist/aircraft-data/aircraft_model.py
Copy-Item -LiteralPath simulation/generate_aircraft.py -Destination dist/aircraft-data/generate_aircraft.py
Copy-Item -LiteralPath simulation/generate_designs.py -Destination dist/aircraft-data/generate_designs.py
npm test
node scripts/document-flight.mjs
```

The lock records the Python 3.12 environment used. Regenerate the base grid and reference fixture when changing the base geometry; regenerate candidates when changing their generator. Source hashes and served Python copies are checked by tests. Refresh the benchmark after numerical changes, then update any affected prose or post claims.

## Implementation map

| File | Responsibility |
| --- | --- |
| `simulation/aircraft_model.py` | Original trainer and reference atmosphere |
| `simulation/generate_aircraft.py` | Original grid and provenance |
| `simulation/reference_cases.py` | Independent original-model reference points |
| `simulation/generate_designs.py` | Nine geometries, 27 complete candidate records and design reference fixture |
| `dist/aircraft-data/trainer-v1.json` | Original model and coefficients |
| `dist/aircraft-data/trainer-designs-v1.json` | Shared axes, nine coefficient grids, candidate models and hashes |
| `dist/flight-physics.js` | Pure physical calculations; no DOM or Firebase dependency |
| `dist/flight-designs.js` | Case list, assessment, exhaustive ranking and condition sweeps |
| `dist/flight-design-worker.js` | Worker initialization and optimize/test jobs |
| `dist/flight.js` | UI state, sliders, selected design, reports, worker results and coaching |
| `dist/flight-3d.js` | Shared replay sampling and renderer using each aircraft's metadata |
| `dist/flight.html`, `dist/trainer-view/` | Main trainer controls, 3D renderer and verified traces |
| `dist/flight-design-lab.html`, `dist/flight.css` | Design lab layout, controls, feedback and disclosures |
| `tests/flight-designs.test.mjs` | Seven candidate optimization and consistency tests |
| `scripts/document-flight.mjs` | Regenerates `docs/aircraft-flight-benchmark.json` without cloud writes |
| `scripts/deploy-flight.cjs` | Preserves remote files and overlays the allowed feature paths |

The catalog's `schemaVersion` is 1; exported flight reports use version 2. Candidate records point to a geometry ID rather than duplicating grids. Worker jobs carry an ID; UI revision checks reject results when conditions changed during work. Preserve this protection when adding cases or slower computations.

## Active priority — improve the current simulation

The user has deferred Feather to address the existing model's limits one by one. The 16 November 2026 [simulation audit](simulation-improvement-audit.md) preserves the original five issues and seven additional gaps. The [item 1 implementation plan](flight-3d-dynamics-plan.md) covers full aircraft motion, followed by truthful rendering and bounded verification. The earlier audit pass was planning only and passed the original 43-test suite. The verified 3D trainer now runs on Firebase Hosting in the tested conditions below.

**Current checkpoint (17 November 2026).** The main Firebase flight page replays the verified true-scale trainer in calm air and a 0.10 m/s crosswind from either side. All three hosted replays passed the departure checks. [Aircraft Flight](https://virtual-aerospace-lab-f22bb.web.app/flight.html) · [Design & weather lab](https://virtual-aerospace-lab-f22bb.web.app/flight-design-lab.html)

The main sequence is items 1 → 2 → 3 → 4 → 5, with necessary mass, envelope, controller and verification prerequisites included in item 1. The historical story/post now identifies this change of priority. The Hosting version remains unchanged.

## Deferred plan for Feather

Recommended objective: **minimize steady motor-off descent rate in still air**, then compare predicted time aloft from the same starting height. Upstream project: [Feather RC Glider](https://github.com/peterdsharpe/Feather-RC-Glider). Its design is not the current trainer; inspect its code, assumptions and license before adaptation.

1. **Separate mission handling from trainer handling.** The case registry is a starting point, not a finished generic framework: the worker still dispatches `optimizeTrainer`, the loader fetches trainer data, and UI wording/checks assume takeoff. Add explicit case selection through the loader, worker and result renderer.
2. **Create a separate Feather model and dataset.** Preserve the trainer files and benchmark. Record which upstream revision and assumptions are used, and distinguish an adapted model from an exact reconstruction.
3. **Add engine-off glide physics.** The current takeoff solver and `flightForces` assume full motor power. Glide needs explicit power state, consistent propeller-off drag assumptions, and a glide equilibrium. The current `trim` solves powered level flight, not descending equilibrium.
4. **Use mission-specific checks and scores.** Show descent rate, time aloft from a fixed height and glide distance. Minimum descent and maximum distance are different goals; do not label one as the other. Do not reuse the trainer's assumed spar limits as Feather evidence.
5. **Compare like with like.** Start with original versus optimized Feather under matching starting height and conditions. Keep trainer takeoff scores in their own case. Delay cross-case comparisons until comparable mission measures are defined.
6. **Verify before enabling the selector.** Test zero motor thrust in glide, decreasing altitude in still air, consistent forces/energy, numerical convergence, mission failures, switching cases and unchanged trainer results. Add browser checks and preserve both cases in deployment and offline asset lists.

First Feather scope: still-air glide with an explicit start height. Powered launch, thermals, circling, gusts and water/solar missions are separate later work.

## Preserve these decisions

- Keep the 3D scene prominent, sliders simple, and explanations short. Put detailed assumptions behind disclosures.
- Separate **design**, **mission** and **conditions**. Moving a weather slider should not silently redesign the aircraft.
- Keep search results labelled with their conditions. A new design or condition edit must invalidate old sweep results visibly.
- Keep model numbers deterministic. AI explains them after consent; it must not replace calculations or invent successful cases.
- Report failures even when a trajectory exists. Keep geometric identity colors separate from result colors.
- Prefer existing static generation and browser calculation before introducing recurring cloud compute costs.

## Release and maintenance

Use Firebase Hosting for the public app. Do not sync or publish the separate private Sites mirror as part of this workflow.

**Do not run plain `firebase deploy` against the local `dist` folder.** Cloud airfoil files are intentionally absent locally. The merge script reads the active manifest, preserves existing files, overlays an explicit list of changed feature files, and stops if another release appears during upload.

From the source root, with the tested Firebase CLI 15.36.0 installed in the existing workspace:

```powershell
node scripts/deploy-flight.cjs --firebase-tools ../../work/npm-cache/_npx/563e52c61acac91b/node_modules/firebase-tools
# Inspect changed paths and preserved file count before publishing.
node scripts/deploy-flight.cjs --firebase-tools ../../work/npm-cache/_npx/563e52c61acac91b/node_modules/firebase-tools --publish
```

That CLI cache path is machine-specific; use another installed CLI directory if needed. New Feather assets must be added to the script's file list. Retain the airfoil cache bypass and no-store policy. New client modules may also need the `dist/sw.js` shell list and cache version updated.

After a numerical change: run the relevant tests, refresh the benchmark, review the app's labels and post numbers, verify in the browser, then publish and confirm the live result. Use `python work/package_aerolab.py` from the workspace root to refresh the source archive. Documentation-only edits do not require a Hosting release.

The current release passed 225 local tests plus live browser checks. Continuous optimization, measured calibration, full aircraft structural validation, Firestore flight saves and verified on-device AI remain future work.

Firebase Hosting version `0b881742a7648802` went live on 17 November 2026 at 21:32 Bangkok time. The previous release was `467c8449e1019f6b`. The browser played the calm and both 0.10 m/s crosswind takeoffs to **Departure checks passed**. The Design & weather lab updated at 16 °C, finished optimization, and returned results for all seven conditions. Aerodynamics loaded all three airfoils and displayed the E387 wind-tunnel overlay. All 11 deployed files matched the local build. The 17 airfoil files matched their pre-release contents and retained the no-store policy.

## Resume prompt

Stage 1E is live in Firebase Hosting version `ab76ffd4e9735d0e`. Flight details shows bank, pitch, heading from the runway and six force magnitudes from the same sample that drives the 3D pose. Follow view can draw their matching world vectors at a common scale. The versioned `aerolab-flight-run` download contains the exact `run.trace[sampleIndex]` on screen, the complete replay, and its environment, solver settings and source hashes. The hosted calm, left-crosswind and right-crosswind downloads matched the displayed values and the verified source traces. All 225 tests passed.

> Start with `npm run dev` and open `/flight.html`. The three wind choices replay exact accepted solver poses. Rebuild browser trace files with `node scripts/export-trainer-view.mjs` after refreshing any of the source verification reports. The original simulator is at `/flight-design-lab.html`. For release, use the manifest-preserving Firebase workflow and validate both flight routes and the hosted airfoil data.

