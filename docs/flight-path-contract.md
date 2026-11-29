# Return-to-path acceptance

The path is the runway centreline **world y = 0**, continuing straight along world x. It is a fixed geometric line, not a recording of the old calm flight's lateral drift. Guidance runs continuously after the unchanged first-liftoff checkpoint. It receives physical state only, never disturbance timing, axis, sign or a future reference trajectory.

Existing attitude/rate/speed/climb-angle recovery gates remain unchanged, including the five-second deadline and two-second hold. The same six signed pulses, 15-second observation, actuator limits, airflow bounds and whole-aircraft site checks remain required.

Additional path gates, fixed before the six-case acceptance run:

| Check | Limit |
| --- | --- |
| Distance from centreline | At most 0.10 m |
| Sideways velocity | At most 0.05 m/s |
| Time to final continuous path band | At most 6 s after the pulse ends |
| Hold inside both path limits | At least 2 s and no later exit before the 15 s endpoint |

These are development objectives for the small trainer, not measured navigation accuracy or runway certification. The original attitude deadline remains five seconds; the additional position deadline does not extend it. A brief centreline crossing while still moving sideways cannot pass. A truncated or unsupported flight, nonfinite sample, or gap in the 10 ms recorded history cannot pass.

The controller banks toward the line and brakes sideways motion using position, velocity, bank and roll-rate feedback. Bank requests are bounded to ±2°. Existing physical controls still move at their specified rates and stay within their existing position limits. The full inertia matrix converts the additional roll-acceleration request to coupled moments before nonlinear allocation. No position, velocity, orientation or disturbance load is overwritten.

Preserve both prior controller modes (`returnToPath: false` for the corrected allocation-only climb and `lateralAllocation: 'legacy'` for the earlier climb). Preserve the original takeoff state/actuator/energy history exactly. Numerical refinement must include positive roll and the largest attitude excursion; path acceptance must agree at each selected step size.
