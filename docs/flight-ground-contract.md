# Stage 1D first slice — low-speed air and wheel contact

Scope: the fixed, empty `trainer-3d-v1`, stationary flat runway, no propulsion, steering, braking, actuator dynamics or automatic takeoff. Keep production assets and the stage 1C data unchanged. This is a development model, not measured trainer performance.

## Airflow

Use a separate distributed-surface approximation below 8 m/s, blended with the unchanged stage 1C AeroSandbox adapter between 8 and 10 m/s; use that adapter alone at and above 10 m/s. The blend is smoothstep and must match both endpoints continuously wherever the AeroSandbox inputs are supported. Above 8 m/s, unsupported AeroSandbox states must still fail; do not hide them behind a fallback. No extension of high-speed crosswind or stall validity is claimed.

At each surface use `V_air_at_CG + omega cross offset`, in body axes. Lift is perpendicular to local crossflow, drag opposes it, and spanwise resistance opposes spanwise flow. Use explicit assumed finite-wing lift slopes, bounded all-angle lift, broadside drag and equivalent fuselage drag areas. These equations remain finite through zero and reverse flow; they are not low-Re measurements or an AeroSandbox extrapolation. Deflection modifies the appropriate surface's effective incidence. The aircraft's mass is unchanged; aerodynamic sample points carry no extra mass. No propwash or ground effect.

Test gates: exact zero loads at rest in still air; finite loads for forward/reverse/sideways flow and rotation at rest; correct force/control signs; mirror symmetry; air-relative/frame consistency; aerodynamic mechanical power no greater than 1e-10 W in still air (lift does no work, drag dissipates); density scaling; boundary continuity <1e-4 N/Nm across a 1e-6 m/s boundary probe; unchanged stage 1C output above the blend; corrupt and unsupported inputs rejected. Numerical gates do not establish physical coefficient accuracy.

## Wheel contact

Body/world axes remain forward/right/down. Wheel positions are uncompressed contact stations measured from the CG, not wheel centres. Three stations form an assumed tricycle gear. Compression is station world-down position minus runway world-down datum. Use normal reaction `max(0, k*compression + c*compressionRate)` only at positive compression. It pushes up, never pulls down. Use point velocity including rotation and apply the force moment about the CG. Spring energy is `k*compression²/2`.

Fixed wheel headings project onto the runway. Rolling and lateral resistance use separate coefficients, smooth velocity regularization and a combined friction ellipse. This is a dissipative approximation: it has low-speed creep, no true static friction, no wheel spin, no braking/steering or tyre contact patch. Airborne wheels supply no force. Over-compression, structural guard strikes and invalid geometry stop the calculation; do not clamp position to the runway or conceal a crash.

Use RK4 with bounded small contact substeps and reevaluated loads; maximum substep 0.5 ms, exposed for refinement. Detect contact changes at the substep endpoints and report their time brackets. These are bracketed events, not exact impact times. Return no new state if any substage fails. Flat runway only. This is compliant contact with limited compression, not a rigid nonpenetration constraint.

Test gates: analytic static load distribution and force/moment balance <1e-8; analytic spring/damper fixture; zero airborne force; all normal loads nonnegative; friction power <=1e-10 W; point/frame and torque consistency; compression/strike failures; settling reaches <1e-4 m/s vertical speed and <0.02 N weight-balance error in the specified fixture; mirrored sideways motion; a drop's mechanical energy never exceeds its initial value by more than 0.2%; three-step refinement at 0.5/0.25/0.125 ms has final position disagreement <1e-4 m and velocity disagreement <1e-3 m/s between the finest pair; event brackets agree within 1 ms. Preserve all 80 existing tests.

These tolerances are fixed before tests. Investigate failures rather than widening them. Controlled takeoff remains a later part of stage 1D.
