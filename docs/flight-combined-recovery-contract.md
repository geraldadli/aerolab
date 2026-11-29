# Small crosswind plus disturbance recovery

Run the existing six signed roll/pitch/yaw torque pulses in each of two constant crosswinds: **−0.10 and +0.10 m/s**. This is twelve cases. Positive wind is air moving right, from the aircraft's left. Preserve the controller, aircraft, airflow data and all physical/recovery limits.

Use a separate **undisturbed reference with the same wind direction, controller, initial setup, environment and integration step** for each comparison. Never compare a windy disturbed flight against a calm reference or the opposite wind. Require identical physical, actuator, energy, guidance-integral and trim histories before the pulse starts.

The original pulse starts at 6.5 s, lasts 0.5 s, and has the same inertia-scaled 0.5 rad/s² nominal strength. Observe every run to 15 s. The controller receives no pulse timing or future reference information. Wind remains constant throughout the airborne continuation from the calm first-liftoff setup. This is not crosswind ground takeoff or a realistic wind-entry/gust test.

Apply the existing two sets of gates together:

- **Relative recovery:** total attitude error ≤0.2°, angular-rate error ≤0.5°/s, airspeed difference ≤0.25 m/s, climb-angle difference ≤0.25°; final continuous recovery within 5 s after the pulse ends, held for at least 2 s through observation end. Demonstrate ≥0.05° selected-axis excitation.
- **Absolute path recovery:** centreline offset ≤0.10 m and sideways speed ≤0.05 m/s; final continuous recovery within 6 s after the pulse ends, held for at least 2 s through observation end.
- **Flight, controls and trim:** supported flight and full-aircraft site passage; unchanged actuator positions/rates and no requested-control saturation; stored trim ≤3°, trim slew ≤1°/s, total bank target ≤2°, and the existing anti-windup invariants. The undisturbed windy reference must itself pass its path, site and trim checks.

At each wind sign, refine the largest attitude excursion, slowest attitude recovery, slowest path recovery, positive-roll case and first failure if any, removing duplicates. Use 2.5, 1.25 and 0.625 ms airborne steps with a matching reference at each step. Preserve the existing refinement gates: peak attitude difference ≤0.02°, attitude/path settling differences ≤0.02 s, terminal coordinate difference ≤0.02 m and terminal angular-rate difference ≤0.002 rad/s. Require agreement of flight, relative-recovery and path acceptance classifications.

A never-settled response is not assigned an invented settling time. Keep numerical verification separate from aircraft acceptance; failed acceptance must remain red. Do not retune the controller or relax a gate to pass this test milestone.
