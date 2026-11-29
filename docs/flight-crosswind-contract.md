# First steady-crosswind climb tests

Test the unchanged path controller in **±0.10, ±0.25 and ±0.50 m/s** lateral wind, fixed in world axes throughout the airborne run. Positive means air moving right, from the aircraft's left; negative means air moving left, from its right. Density, viscosity, aircraft, payload and propulsion assumptions remain unchanged.

Start each airborne experiment from the same calm first-liftoff checkpoint at approximately 3.22 s, without changing its physical state or actuator state. The earlier calm takeoff is retained as setup history. The new wind is the environment of that airborne initial-value problem. This does **not** validate crosswind ground handling, crosswind takeoff, or a realistic spatial/temporal wind-entry transition. No gust model or arbitrary wind ramp is implied.

Every airborne force, control calculation, nonlinear allocation, propulsion calculation and airspeed measurement must use the same environment. Wind changes air-relative velocity; the target line and sideways velocity remain ground-referenced. Never add wind directly to aircraft position or overwrite ground velocity to force tracking.

Keep all existing actuator, airflow, straight-climb and site limits. Keep the current path gates: absolute centreline error ≤0.10 m, sideways speed ≤0.05 m/s, final continuous band entered within 6 s of airborne initialization, and at least 2 s in band through the 15 s endpoint. Here the clock starts at climb entry and the wind remains present. This is not the earlier pulse-end clock. A compensated bank angle may differ from calm flight, so comparing attitude against a calm reference is not a crosswind acceptance rule.

The original six calm torque-disturbance cases must still pass their unchanged attitude and path gates, with identical state/actuator/energy histories. This first crosswind matrix has no simultaneous torque pulses. Mixed wind/disturbance tests are a later scope.

Separate software verification from flight acceptance. Completed flight and obstacle clearance do not excuse a persistent path offset. Retain failures and unsupported states. Refine both signs of the largest tested wind and one accepted nonzero case if available, using 2.5, 1.25 and 0.625 ms airborne steps. Fixed numerical gates: terminal coordinate difference ≤0.02 m, terminal angular-rate difference ≤0.002 rad/s and settling-time difference ≤0.02 s when both runs settle; acceptance classifications must agree. Two never-settled runs agree on that classification without inventing a settling time.

No controller tuning, new aerodynamic data, wider control limits or public deployment is part of this test checkpoint. These are model predictions with perfect state information, not measured crosswind capability.
