# Small disturbance recovery — first test results

Historical checkpoint: **17 November 2026, before the allocation fix**. **179 software tests pass; five of six flight-recovery cases are accepted. Positive roll fails the recovery rule.** The controller gains, current public simulation and local 3D preview remain unchanged.

![Six computed disturbance responses, with the failed positive-roll case in red](assets/disturbance-recovery-before-fix.png)

*Diagnostic plots from the computed runs, not a flight measurement or website screenshot. Shading marks the torque pulse; the dotted line marks the settling deadline. The left plots show total attitude error relative to the undisturbed climb. The right plots expose lateral displacement that attitude recovery alone does not remove.*

Superseded by the [right-roll correction](flight-motion-lateral-recovery-fix.md): all six now pass. The numbers and failure discussion below preserve the earlier result. The compact historical report retains assessments and error histories; the original full-run file hash is recorded. The commands below now run the corrected model. Reconstruct the old controller with `createCalmClimb(calibrated, {lateralAllocation: 'legacy'})`.

## What we tested

Once the trainer had established sustained climb, we gave it a short turning-force pulse about one axis. At 6.5 s the pulse starts, rises smoothly, and ends at 7 s. Each axis is tested in both directions. The aircraft pose is never reset and the controller is not told to cancel the disturbance in advance.

The nominal pulse scale is 0.5 rad/s² multiplied by the relevant diagonal inertia: peak moments approximately 0.0813 N·m in roll, 0.1292 N·m in pitch and 0.2038 N·m in yaw. Full coupled dynamics calculate the actual response. The measured-in-model excursions are small, approximately 1.3–2.5° relative to the reference; these are not commanded angles or physical test measurements.

The [fixed recovery contract](flight-disturbance-contract.md) requires all attitude/rate/speed/climb-angle differences to return inside their bounds within five seconds after the pulse ends, then remain there for at least two seconds and through the rest of the observation. Flights are observed to 15 s.

## Results with the existing controller

| Disturbance | Peak total attitude difference | Time to final continuous recovery band, after pulse | Result |
| --- | --- | --- | --- |
| Negative roll | 1.52° | 1.87 s | Accepted |
| Positive roll | 1.50° | 7.51 s | **Failed: too slow; only 0.49 s remaining in band** |
| Negative pitch | 1.29° | 2.61 s | Accepted |
| Positive pitch | 1.29° | 2.45 s | Accepted |
| Negative yaw | 2.55° | 3.52 s | Accepted |
| Positive yaw | 2.20° | 2.83 s | Accepted |

Positive means a body-axis torque tending to bank right, pitch nose-up or yaw right, respectively. The responses need not mirror each other: the present powered aircraft and its bounded nonlinear aerodynamic/control model are not an imposed symmetric test fixture.

The positive-roll case does reduce its roll disturbance. The failure is in the combined response: a coupled heading error takes longer to settle. At 15 s its total attitude error is approximately 0.167°, but it has only been continuously inside all recovery bounds for 0.49 s. It therefore cannot pass either the five-second settling deadline or two-second hold requirement. This does **not** establish that the response diverges or can never recover.

It also ends approximately **1.13 m sideways from the undisturbed trajectory**. The positive-yaw case recovers its attitude within the rule yet retains approximately **0.84 m lateral offset**. The controller does not currently command a return to the original spatial path. Both offsets remain visible in the report rather than being reset away.

All six cases complete the supported flight window, remain within achieved control-position/rate limits, show no requested-control saturation after excitation and pass the default finite-obstacle/runway checks. Site passage is distinct from recovery acceptance: being clear of the obstacle does not make slow recovery acceptable.

## Verification and reproducibility

The unchanged default flight and pre-disturbance histories are retained. Unit checks cover the signed pulse and its analytical impulse, independent free rigid-body response, quaternion sign equivalence, transient false recovery, missing excitation, short observation and saturation rejection.

The largest attitude excursion (negative yaw) and the failed recovery (positive roll) are compared at 2.5, 1.25 and 0.625 ms airborne steps, with a matching undisturbed reference for each. See the [machine-readable report](flight-disturbance-before-fix.json) for fixed gates, all runs, errors, timestep differences and source hashes. Both selected cases retain their acceptance classifications. The largest differences across the comparisons are approximately 0.00846° in peak attitude error, 0.01 s in settling time, 0.00290 m in terminal position and 0.00000606 rad/s in terminal angular rate; all meet their fixed numerical gates. Verification success is deliberately separate from `allRecoveryCasesAccepted`, which is **false**.

```powershell
npm test
node scripts/verify-disturbance-recovery.mjs
node scripts/check-disturbance-acceptance.mjs
../../work/aerosandbox-env/Scripts/python.exe scripts/plot-disturbance-recovery.py
```

The experiment generator returns success when its numerical verification checks pass, even when an aircraft recovery case fails. The separate acceptance command checks source hashes and returned **exit code 2** for this historical result (the corrected checkpoint now returns 0). Do not interpret a green software-test run as acceptance of all six aircraft responses.

Implementation: `simulation/runtime/climb-disturbance.js`, `disturbance-recovery.js` and optional disturbance/observation settings in `calm-climb.js`. Setting no disturbance preserves the normal run. The pulse is applied at RK stages and its input impulse is recorded only over accepted steps. If the scheduled pulse arrives before sustained climb is established, the run fails explicitly. No new dependencies or aerodynamic datasets were added. Upstream: [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox).

## Next objective at this historical checkpoint

Investigate positive-roll recovery and the coupled heading response before claiming robust climb recovery. Check lateral aerodynamic/control coupling and control allocation, then test any proposed controller change against **both signs of all three axes**, the existing site checks and the frozen calm baseline. Treat return-to-path guidance as a separate objective. Do not simply relax the current gates or assume that increasing a gain is the answer.

These tests use artificial body moments on the fixed, empty trainer in calm sea-level air. They do not establish gust response, crosswind acceptance, stall recovery, actuator faults, sensor realism, global stability or measured real-aircraft handling. Feather and wider production integration remain deferred.
