# Problem 7 · Matched flight recording intake

**Status · Awaiting a matching physical airframe and recording.** The local archive contains AeroLab’s simulation and published comparison flights on other aircraft. The public search found a Spirit 100 flight-test study that used SD7037, along with SD7037 wind-tunnel measurements. The Spirit 100 is a separate airframe, and the tunnel data describes an airfoil section. The AeroLab trainer’s comparison reference remains **1.8825 s** from the recovery command and **2.071 m** of height loss from the initial trim. [Trainer baseline](trainer-recovery-spanwise-stability.md) · [Spirit 100 flight-test study, Chapter 4](https://repository.lib.ncsu.edu/server/api/core/bitstreams/73ea6ed2-db56-4b84-8a9d-972c4255792b/content) · [UIUC SD7037 data](https://m-selig.ae.illinois.edu/pd/pub/lsat/vol3/SD7037D.LFT)

## Match the test article and the maneuver

Record the as-built dimensions and incidence of the 2.15 m SD7037 wing, the tail and controls, and the loaded mass and center of gravity. The reference model has **2.531 kg** loaded mass, **0.2568 kg·m²** pitch inertia, and **250 g** centered laterally and placed **150 mm aft** of the empty center of gravity. Include propeller state, actual elevator position, and conditions at the start of the comparison. These establish whether the logged run is comparable to the balanced **12.8°** power-off case using the same elevator command logic. Save the original logs and calibration records. [Reference mass and balance](trainer-power-off-level-stall.json) · [Physical evidence requirements](trainer-physical-stall-evidence.md)

## Export the synchronized recording

Use a common time axis for trim, the recovery command, and these channels. Retain the measurements before trim, through the complete recovery window, and after it.

| Field | Meaning |
| --- | --- |
| `timeS` | Seconds on the common time axis |
| `alphaDeg` | Calibrated angle of attack relative to the air |
| `airspeedMs` | Calibrated airspeed in m/s, with the processing and speed convention recorded |
| `altitudeM` | Altitude in metres on one continuous reference |
| `rollRateDegS`, `pitchRateDegS`, `yawRateDegS` | Body-axis rotation rates in degrees per second |

Save the channels as a JSON `samples` array alongside `trimStartS` and `recoveryCommandS` on the same time axis. Set `sourceKind` to `physical-flight` and `alphaReference` to `air-relative`. Use `recordingReference`, `configurationReference`, `calibrationReference`, and `clockSyncReference` to identify the original log, as-built record, sensor calibrations, and evidence of channel alignment. Record the supported maximum sample interval as `maxSampleGapS` based on the logging and synchronization evidence. Review alignment error and any gaps before resampling so the export preserves them.

```powershell
python scripts/check-trainer-recovery-recording.py flight.json intake-results.json
```

The check uses the simulation’s 0.50 s hold with **−4° to +8°** angle of attack, at least **8 m/s** airspeed, and pitch rate within **12°/s**. It reports elapsed time from the logged command, height loss from trim and from the command, and observed roll and yaw. An unsupported gap before confirmation leaves the recovery unconfirmed for that record. Matching and measurement uncertainty still need review before interpreting the differences as a model validation result.
