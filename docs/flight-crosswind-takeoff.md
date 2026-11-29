# Takeoff in a small steady crosswind

17 November 2026. The development trainer now runs with a constant **0.10 m/s crosswind from either side**, from rest through ground roll, rotation, liftoff and climb. The two cases use the fixed 2.2 kg empty trainer, sea-level reference air and the default dry runway.

The takeoff controller, aerodynamic loads and propeller all use velocity relative to the same moving air. The wheel forces still use each wheel's speed relative to the runway. There is already airflow with the plane parked, but its initial ground velocity is zero. At climb entry the solver takes the takeoff's last state, achieved controls, battery energy and wind, then continues from there.

| Checkpoint | Wind from right | Wind from left | What the verifier checks |
| --- | ---: | ---: | --- |
| Powered acceleration | 1.88 s | 1.88 s | At least 8.5 m/s airspeed with all three wheels loaded |
| Nose wheel lifts | 2.46 s | 2.46 s | Rotation command after at least 11 m/s, then nose clearance and loaded main gear |
| First all-wheel separation | 2.53–2.54 s | 2.53–2.54 s | Positive gaps and zero normal force on all wheels |
| Initial climb checkpoint | 3.22 s | 3.22 s | At least 0.25 s continuous separation, 0.5 m CG height, 0.1 m wheel gaps and upward velocity |
| Entire aircraft above the 15 m plane | 12.43–12.44 s | 12.43–12.44 s | Clearance held for at least 0.5 s with sustained climb |
| Departure obstacle passed | 12.78–12.79 s | 12.78–12.79 s | Entire conservative envelope beyond the obstacle after a clear approach |
| Final centreline offset at 15 s | 0.30 mm right | 0.59 mm left | Position and sideways speed within the existing path limits |

Times are from the start of the run. The initial climb checkpoint is about 22.22 m down the runway in both cases. The standard run checks the acceleration and rotation stops independently and compares their histories with the corresponding full-flight prefixes.

The existing takeoff, airflow, control, battery and climb limits apply. Rotation and liftoff require fully calibrated airflow. The verifier checks the full aircraft envelope against the six-metre corridor from the first ground sample through the departure obstacle. The climb uses the original 15 m plane clearance and six-second centreline settling gates, with settling timed from climb controller entry.

Both wind directions pass with contact substeps of 0.50, 0.25 and 0.125 ms and corresponding airborne substeps of 2.5, 1.25 and 0.625 ms. All four refinement comparisons pass the original takeoff, climb and obstacle tolerances. The largest position difference at the takeoff checkpoint or flight endpoint is 0.57 mm, within the 20 mm tolerance. All 222 software tests pass, including rejection of out-of-range wind and a no-power case that stays on the ground.

Run the checkpoint and inspect the [saved flight and verification results](flight-crosswind-takeoff-verification.json).

```powershell
node scripts/verify-crosswind-takeoff.mjs
npm test
```

In the development solver, pass `{takeoffCrosswindMs: -.1}` or `{takeoffCrosswindMs: .1}` to `runCalmTakeoff` for a takeoff checkpoint, or to `runCalmClimb` for the full 15-second flight in the same wind. Positive wind means the air moves to the aircraft's right. The fixed contact model uses compliant gear and assumed tyre friction. The times and offsets above are simulation outputs for this configuration. Ground handling with larger winds or different loads needs separate verification.

The aerodynamic data comes from the pinned [AeroSandbox repository](https://github.com/peterdsharpe/AeroSandbox).
