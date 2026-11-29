# Bounded steady-wind compensation

Add a position-error trim integrator to path guidance. It does not read declared wind, torque-pulse timing or future reference data. Start trim at zero after the unchanged first-liftoff checkpoint on every run. Commit updates only after accepted integration steps.

Trim is limited to ±3° of bank-command bias and changes at no more than 1°/s. The **total bank target remains limited to ±2°** after feedback and trim are combined. These are different quantities: feedback can offset a bias larger than the final bank command. Physical control positions, slew rates, airflow and mission limits stay unchanged.

Prevent outward accumulation when the total bank target is clipped. If a lateral actuator is saturated or still rate-limited, prevent trim buildup; allow existing trim to unwind toward zero without crossing zero and building the opposite sign while blocked. Discard excess at the trim bound. Do not keep a hidden unbounded accumulator.

A new outer path-feedback profile is paired with the integrator. Its small-angle fifth-order design is a starting approximation; acceptance depends on nonlinear simulations. The original inner attitude gains are preserved. Keep the previous path controller exactly reproducible through `steadyWindCompensation: false`, as well as the older allocation-only and legacy modes.

Retest all six calm disturbances and the same six airborne crosswind cases at ±0.10, ±0.25 and ±0.50 m/s. Preserve every attitude, path, control, airflow and site acceptance gate from the earlier contracts, including the original five-second attitude recovery and six-second path deadlines. Match each new calm disturbance to the new controller's own undisturbed reference; the new default climb is expected to change after first liftoff.

Refine the existing selected calm and crosswind cases at 2.5, 1.25 and 0.625 ms. Verify trim magnitude, rate, reset and anti-windup invariants on the actual traces. Test output/actuator blocking and reversal independently with synthetic controller inputs. These synthetic limit tests do not establish stronger-wind flight capability.

Crosswind entry remains an airborne initial-value experiment after calm takeoff setup, not a validated wind transition or crosswind takeoff. No mixed wind/torque-disturbance acceptance, gust model, stronger wind, measured validation or public deployment is included.
