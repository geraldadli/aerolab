# Stage 1D — sustained climb and 15 m clearance

Checkpoint: **17 November 2026**. The separate trainer now continues from its unchanged first-liftoff checkpoint, sustains a controlled climb, and clears a declared 15 m horizontal plane with its whole conservative envelope. A separate local 3D replay follows the recorded six-axis motion. The public simulator and its sliders remain unchanged.

## What you can see

![Local true-scale envelope inspection after the clearance hold](assets/climb-clearance-preview.jpg)

*Actual local development replay, captured 17 November 2026. Green outlines are the conservative aircraft bounds used for clearance; they are not a detailed skin mesh. The camera moves closer in Inspect aircraft mode; aircraft dimensions remain physical. The public ATC screenshots elsewhere still show the previous solver.*

The trainer rolls and lifts off exactly as before. At 0.5 m CG height, climb guidance takes over: throttle adjusts speed and the controls guide the climb angle. The blue line shows the CG path. An amber plane marks 15 m; the lowest-bound marker turns green only after the whole envelope is above it. The final success label waits another half-second and requires a sustained climb window.

| Checkpoint | Default computed result |
| --- | --- |
| Existing initial-climb checkpoint | 3.22 s; 0.502 m CG height, unchanged |
| Three-second sustained climb | 6.22 s |
| Whole-envelope 15 m crossing | Bracket 12.43–12.44 s; approximately 162.8 m forward CG distance |
| Clearance hold complete | 12.94 s; approximately 170.4 m forward CG distance |
| Final lowest bound / CG height | 15.798 m / 15.984 m |
| Final speed / climb rate | 15.235 m/s / 1.574 m/s |
| Final sideways displacement | 0.365 m; inside the declared ±2 m CG corridor |
| Electrical energy, including initial takeoff | Approximately 0.538 Wh |

These values belong to this assumed 2.2 kg trainer model in calm sea-level air. They are not measured takeoff performance and must not be ranked against the old planar solver as a design improvement: propulsion, dynamics, controller and clearance definitions differ.

![Computed climb height and speed histories](assets/climb-controller-verification.png)

*Calculated data, not a flight measurement. CG height and whole-envelope height are distinct; the shaded interval is the clearance hold.*

## Definition and evidence

The [climb contract](flight-climb-contract.md) defines success and fixed numerical gates. Clearance is the minimum height of conservative component boxes, wheel spheres and the complete swept propeller disk under the computed orientation. It is exact for those declared shapes. The plane does not represent a vertical obstacle at the runway end; finite obstacles, runway boundaries and flexible geometry remain open.

The original 137 tests remain, with 13 new checks for envelope extrema, sustained climb, failures, refinement and true-scale replay: **150 tests** in total. The takeoff state/controls through 3.22 s are compared exactly. Airborne steps of 2.5, 1.25 and 0.625 ms pass the fixed gates; the finest pair differs by approximately 0.000089 m at clearance and 0.000296 m in terminal position. The angular-rate difference is 0.00000645 rad/s; it meets the gate but is not monotonically decreasing across all three steps, so this is agreement within tolerance rather than a claimed convergence order.

The independent geometry consistency check passes 108 component/control cases: 27 control combinations, each covering the three wings/tails and fuselage. AeroSandbox's mesh routine does not itself deflect the control coordinates, so the checker explicitly modifies the airfoil coordinates before meshing. Box containment is checked separately from flight dynamics. The propeller disk and wheel spheres are explicit assumed bounds.

Browser verification covers play/pause, reset, exact-sample scrubbing, all three camera choices, keyboard camera orbit, amber crossing/hold feedback and green final success. A scrubber endpoint rounding issue found during inspection was corrected by selecting integer sample indices. No browser console errors were observed. Mobile viewport verification is not part of this checkpoint.

- [Machine-readable climb report](flight-climb-verification.json): full runs, failures, fixed gates and source hashes.
- [Geometry report](flight-clearance-geometry-verification.json): bounds checks against pinned AeroSandbox geometry.
- [Previous takeoff report](flight-takeoff-verification.json): reverified original checkpoints and contact refinements.
- [Upstream AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox).

## Run and continue

From the `outputs/aerolab` source directory:

```powershell
npm test
node scripts/verify-climb.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/verify-clearance-geometry.py
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-climb.py
node scripts/serve-climb-preview.mjs
```

Open `http://127.0.0.1:4183`. The preview serves only the development replay/runtime files on loopback. It loads a verified recording; it does not run the large surrogate live or imply weather/payload support. The Python commands use the workspace's existing pinned environment; on another machine install `simulation/requirements-lock.txt` in a virtual environment first.

Runtime: `simulation/runtime/calm-climb.js`, `aircraft-clearance.js`; optional airborne guidance added to `calm-takeoff.js` with its default behavior preserved. Replay: `simulation/preview/`. No `dist/` files or production deployments changed.

Next: define a finite obstacle and runway corridor using physical aircraft extents; add disturbance recovery and broader condition acceptance before integrating this solver with the production sliders, force arrows and original/optimized comparisons. Keep measured propulsion, geometry and flight validation separate. Item 1 and item 12 remain open; Feather stays deferred.

Subsequent checkpoint: [finite obstacles and runway boundaries](flight-motion-finite-site.md), 17 November 2026. The flight and height-plane result described here remain unchanged.
