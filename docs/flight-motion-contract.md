# Flight motion contract v1 — stages 1A/1B

Frozen 16 November 2026. This defines a free rigid body, not a new aerodynamic trainer. Runtime module: `simulation/runtime/rigid-body.js`. It has no DOM, Firebase, external dependency or import from the legacy simulator. Production remains unchanged.

## Baseline and compatibility

`tests/fixtures/legacy-trainer-v1.json` freezes all existing `dist` file hashes, all 27 default candidate evaluations and original/selected full trajectories for seven conditions (14 runs). Frozen source bytes preserve current behavior; numerical comparison allows absolute 1e-9 plus relative 1e-10 per field. Do not regenerate the reference to hide a regression. `scripts/freeze-flight-baseline.mjs` refuses to overwrite it. A future intentional app change must explicitly retire/narrow the byte-preservation guard while retaining numerical regression coverage and recording why.

Legacy `heightM` begins at zero and reaches 15 m; it is the original solver reference, not a measured CG height above ground or a swept-aircraft clearance test. Keep this definition in legacy comparisons. New state stores the actual **centre-of-mass** location relative to the chosen world origin. World z=0 is the runway plane; physical CG height is `-positionWorldM[2]`. A later ground-contact adapter must initialize CG above the runway using geometry. No +0.5 m drawing offset, lane offset or 2.5× display scale enters physics. Do not silently reinterpret the old 15 m result as full-aircraft clearance.

## Frames, signs and units

- World: local flat, nonrotating runway frame; x along departure direction, y right, z down. Origin is a specified runway datum. This is a local approximation, not a global Earth/geodetic model.
- Body: x forward, y right, z down, centred on the centre of mass. Positive rotations follow the right-hand rule: roll lowers the right wing, pitch raises the nose, yaw turns the nose right from level.
- Geometry: AeroSandbox geometry is x aft, y right, z up. Vectors convert with `diag(-1,1,-1)`; tensors convert with `T I Tᵀ`. Points must first subtract the centre of mass. Forces/moments already expressed in AeroSandbox **body** axes must not be flipped again.
- Orientation: Hamilton quaternion `[w,x,y,z]`, active **body-to-world** rotation. `q` and `-q` describe the same pose. Composition `a*b` applies b then a. Euler helpers use intrinsic yaw-pitch-roll, returned as `[roll,pitch,yaw]`, radians. At vertical pitch the Euler display is nonunique; dynamics remain quaternion-based.
- Inertia: full symmetric 3×3 body-frame matrix about the centre of mass, kg·m². Off-diagonal entries are the actual signed tensor entries, e.g. `Ixy = -∫xy dm`, matching AeroSandbox `MassProperties`, not unsigned CAD products.
- Forces: N; moments about centre of mass: N·m; positions: m; velocities: m/s; angular rates: rad/s; time: s; mass: kg. No implicit degrees or conversions.

## State and model schema

```js
const body = createRigidBody({
  massKg: 2,
  inertiaBodyKgM2: [[0.2,0,0],[0,0.3,0],[0,0,0.4]]
}); // Example rigid body, NOT trainer mass properties.
const state = createState({
  timeS: 0,
  positionWorldM: [0,0,-10],
  velocityWorldMs: [15,0,0],
  orientationBodyToWorld: [1,0,0,0],
  angularVelocityBodyRadS: [0,0,0]
});
```

Mass and inertia remain constant during a free-flight step. Model creation rejects nonfinite/nonpositive mass, asymmetric or singular/nonpositive inertia, ill-conditioned tensors and inertia violating physical principal-moment inequalities. `createState` explicitly normalizes finite nonzero quaternions; stepping requires already-unit input. Missing required model/state fields, nonfinite state, invalid step size or invalid loads throw; there is no fallback “successful” run. State and model objects are copied and frozen.

## Loads and integration

`stepRigidBody(body,state,dtS,loads)` integrates one RK4 step. `loads` is a pure synchronous function of a read-only stage state, called at each RK4 stage. It returns **all three** arrays:

```js
{
  forceBodyN: [0,0,0],     // body-following forces, e.g. thrust
  forceWorldN: [0,0,body.massKg * 9.80665], // e.g. gravity
  momentBodyNm: [0,0,0]   // total external moment about centre of mass
}
```

Gravity is explicit and included once; the engine adds none automatically. World-frame forces are applied at the centre of mass. Off-centre body loads use `loadAtPoint(forceBodyN,offsetBodyM)` to compute the force and `r × F` moment, then the caller sums loads. Wind is not itself a force: `airRelativeVelocityBody(state,windWorldMs)` returns the air-relative body velocity for a future aerodynamic adapter. Wind vectors describe where air moves **toward**; positive legacy headwind maps to negative world x.

Equations: `positionDot = velocityWorld`; `velocityDot = (R forceBody + forceWorld)/mass`; `omegaDot = I⁻¹(moment − omega × (I omega))`; `quaternionDot = 0.5 quaternion ⊗ [0,omega]`. No rotor angular momentum, changing inertia, actuator/controller, aerodynamics, contact, ground collision or event detection is implied. Full RK4 substages use evolving state/time, and accepted orientation is normalized. Step size must be positive and at most 0.1 s; this is an API guard, not an accuracy guarantee. Step refinement must justify each use.

Mass utilities combine components using their individual CGs and full tensors, shifting each by the parallel-axis theorem. They require tensors already expressed in a common body frame. They do not infer trainer inertias from the existing pitch-only records.

## Verification gates fixed before implementation

| Stage 1B case | Gate |
| --- | --- |
| Frame round trip, rotation length, quaternion sign equivalence | Absolute error ≤ 1e-10 for unit-scale fixtures |
| Analytical translation, gravity and constant force, 10 s | Position/velocity error ≤ 1e-9 |
| Constant principal-axis torque / spherical free spin, 10 s | Angular rate error ≤ 1e-10; orientation vector error ≤ 1e-7 at dt=0.01 s |
| Off-diagonal tensor and coupled-axis acceleration | Compare with separately computed reference; include all off-diagonal entries |
| Torque-free asymmetric body, 10 s | Maximum relative energy and world angular momentum drift < 1e-5; dt=0.04, 0.02, 0.01 s must converge |
| Symmetric planar free-body fixture, 10 s | Sideways drift < 1e-6 m; bank/heading < 1e-6 rad |
| Quaternion normalization and vertical-pitch passage | Norm error ≤ 1e-10; no nonfinite state through ±90° pitch |
| AeroSandbox/SciPy reference trajectories | Over all stored samples: position/velocity < 1e-6, body rate < 1e-7, orientation basis-vector error < 1e-7 at dt=0.005 s |
| RK4 against reference, dt=0.04/0.02/0.01 s | Combined final-state error decreases by >8× per halving for a smooth coupled case above floating-point noise |
| Input validation and callback behavior | Reject corrupt state/loads/inertia; preserve caller inputs; deterministic identical results |

Independent reference uses pinned AeroSandbox 4.2.10 body-velocity/Euler equations and SciPy DOP853, a different state representation and integrator from the JavaScript world-velocity/quaternion RK4 engine. Use non-singular Euler trajectories for cross-comparison; analytic quaternion tests cover vertical-pitch passage. This checks implementation consistency, not measured aircraft accuracy or NASA-case compliance. The [stage 1C checkpoint](flight-motion-stage-1c.md) now covers bounded trainer aerodynamics and control geometry. The [first stage 1D slice](flight-motion-stage-1d-ground.md) now adds assumed low-speed airflow and compliant wheel contact in a separate bench. Actuators, controlled crosswind response, legacy takeoff parity and UI integration remain pending.

## Assumption and evidence ledger

| Input/model | Evidence/status |
| --- | --- |
| Legacy trainer | Existing illustrative AeroSandbox-generated model, preserved byte-for-byte |
| Kernel test bodies/loads | Explicit synthetic mathematical fixtures; no claim of physical trainer identity |
| Rigid-body equations | Cross-checked against pinned AeroSandbox source and analytical solutions |
| Flat world and constant mass/inertia | Deliberate scope of this stage |
| Trainer full inertia, lateral aero and control geometry | Added in the separate [stage 1C model](flight-motion-stage-1c.md); assumed dimensions and bounded aerodynamic predictions, not measurements |
| Ground contacts and automatic takeoff | Compliant contact added in a separate stage 1D wrapper; controlled takeoff remains pending |
| Measured aircraft validation | Still open; passing these gates does not close it |
