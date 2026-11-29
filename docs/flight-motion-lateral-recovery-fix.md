# Right-roll recovery — corrected control allocation

Historical allocation-fix checkpoint: **17 November 2026. 191 software tests pass; all six small-disturbance recovery cases pass the unchanged limits.** This updates the separate development model and its calm replay. The public planar simulator is unchanged.

![Right-roll response before and after correcting the control calculation](assets/right-roll-recovery-fix.png)

*Computed model results. Each disturbed flight is compared with its matching calm reference. The middle panel shows the yaw component of the relative attitude rotation vector, not an independent Euler-heading measurement. The lower panel keeps the remaining sideways displacement visible.*

Subsequent work: [return-to-path guidance](flight-motion-return-to-path.md) now addresses the displacement. Numbers below describe the allocation-only controller before that change; the current full report and replay use the latest controller. The [pre-guidance evidence](flight-before-path-guidance.json) preserves those assessments.

## What went wrong

The controller asks for a turning moment, then calculates the aileron and rudder positions needed to produce it. The old calculation sampled each control at zero and **+1°**, then extended that straight line to negative control positions. The actual aerodynamic model is nonlinear, so the requested moment and the resulting moment did not always match.

In the frozen right-roll state at 10 seconds, this left a **−0.00697 N·m yaw-moment error**. Roll appeared to recover while the nose continued to settle slowly. The correction solves the actual coupled roll/yaw moment equations inside the existing ±4° control range. That same frozen state's yaw-moment error falls below **0.000000001 N·m**. This is consistency with the implemented aerodynamic model, not measured aircraft accuracy.

No attitude gains, pulse strengths, aircraft data, actuator rates, mission bounds or recovery thresholds changed. Elevator and throttle requests are preserved. The lateral solve is applied after the existing 3.22-second first-liftoff checkpoint; actuator movement remains rate-limited. Failed or unreachable solves stop explicitly rather than silently extending the supported range.

## Six disturbances, same rules

Settling is measured after the 0.5-second pulse ends. All attitude, rate, speed and climb-angle errors must enter their final continuous recovery band within **5 seconds**, then stay there for **at least 2 seconds** and through the 15-second observation endpoint.

| Disturbance | Previous settling | Corrected settling | Result |
| --- | ---: | ---: | --- |
| Roll left | 1.87 s | 1.87 s | Pass |
| Roll right | **7.51 s — failed** | **1.87 s** | Pass |
| Pitch down | 2.61 s | 2.61 s | Pass |
| Pitch up | 2.45 s | 2.45 s | Pass |
| Yaw left | 3.52 s | 2.82 s | Pass |
| Yaw right | 2.83 s | 2.82 s | Pass |

Right roll remains continuously inside all recovery bounds for **6.13 seconds**, versus 0.49 seconds previously. At the observation endpoint its total attitude difference is **0.00848°**, versus 0.167° previously. Its relative yaw component is approximately −0.00549°. All six complete the supported flight window, respect actuator position/rate limits without requested saturation, and pass the existing whole-aircraft finite-obstacle/runway checks.

![All six corrected disturbance responses](assets/disturbance-recovery-before-path.png)

## What stayed working

- Hash checks match the original state, actuator and energy history through first liftoff exactly. The `lateralAllocation: 'legacy'` factory option reproduces the entire old default climb history exactly.
- Default development climbs pass at 2.5, 1.25 and 0.625 ms integration steps. The calm replay is regenerated from the corrected model, version `trainer-calm-climb-2`.
- The largest-excursion case (negative yaw) and the original failure (positive roll) pass at all three step sizes. Maximum differences are 0.00437° peak attitude, 0.020 s settling, 0.00149 m terminal coordinate and 0.00000757 rad/s terminal rate. The yaw settling comparison reaches the existing 0.02-second gate; it does not provide extra numerical margin.
- All 191 software tests pass, including 12 new allocation checks: known nonlinear roots, both control signs, boundaries, unreachable targets, unchanged inputs/gains and frozen aircraft cases. Finite-site regression scenarios retain their expected pass/fail/incomplete results.

The [allocation report](flight-lateral-allocation-verification.json) records before/after moments, baseline hashes and unchanged gates. The [current recovery report](flight-disturbance-verification.json.gz) contains full traces, refinement results and source hashes. The [historical checkpoint](flight-motion-disturbance-recovery.md), [compact original evidence](flight-disturbance-before-fix.json) and frozen test states preserve the original failure; historical source hashes identify the earlier code and are not current verification hashes.

```powershell
npm test
node scripts/verify-lateral-allocation.mjs
node scripts/verify-climb.mjs
node scripts/verify-flight-site.mjs
node scripts/verify-disturbance-recovery.mjs
node scripts/check-disturbance-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-disturbance-recovery.py
```

The final acceptance command now returns **0**. Runtime implementation: `simulation/runtime/lateral-allocation.js` and `calm-climb.js`. Aerodynamic source remains [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox), with the existing pinned data; no dependency or dataset was replaced. The Python environment path above is local to this workspace.

## Remaining limits and next decision

The right-roll run still ends **1.20 m sideways** from its calm reference. Heading recovery does not undo the displacement accumulated while banked. Return-to-path guidance needs its own target, bounded steering and acceptance tests; it is not included in this fix.

The lateral solver matches roll/yaw moments at the requested elevator. Small pitch-moment coupling remains and is recorded in the allocation report (about 0.000063 N·m at the frozen 10-second right-roll state); pitch recovery passes without changing its controller. Position/rate dynamics mean an actuator does not instantly reach the requested position.

Acceptance remains limited to six artificial small torque pulses on the fixed empty trainer in calm sea-level air. Larger disturbances, crosswind/gusts, sensor errors, stall, measured propulsion and real-flight validation remain open. This closes this right-roll regression, not the whole twelve-item simulation register. No wider flight behavior or Feather work was started.
