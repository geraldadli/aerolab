# Finite obstacles and runway boundaries

Checkpoint: **17 November 2026 — 172 tests pass.** The trainer's existing calm-air recording now has full-envelope site checks and an interactive local preview. The controller, original takeoff history and public Firebase simulation remain unchanged.

![Default finite obstacle and runway site passing in the local 3D replay](assets/finite-obstacle-passed.jpg)

*Actual local development screenshot. The outlined box is a finite obstacle, not a height line. Green means this recorded path passes the declared conservative site checks; it is not measured flight validation.*

## What changed

Previously, we asked whether the lowest part was above 15 m. That is useful, but it does not tell us whether the aircraft reached that height before the obstacle, whether a wing clipped its side, or whether the tail passed its far edge.

Now the obstacle has a position, width, depth and height. Each wing, tail, fuselage, wheel, strut and the swept propeller participates. The checker follows the aircraft between recorded poses, so a thin obstacle cannot simply disappear between frames. A doubtful interval blocks the result rather than becoming a green pass.

The runway check also grew beyond the CG. A narrow corridor can reject the wings even when the wheels fit. A short runway rejects a departure-end crossing while any part remains too low. These conservative rules are stated explicitly in the [contract](flight-finite-site-contract.md).

## Recorded results

| Scenario | Result |
| --- | --- |
| Default: runway end 160 m, corridor width 6 m, obstacle at 165–167 m, height 15 m | Passed; complete runway departure by 12.33 s and the whole aircraft past the obstacle by 12.79 s |
| Minimum full-aircraft side margin on the default trace | Approximately 1.715 m |
| Move obstacle to 150–152 m | Blocked: fuselage reaches the obstacle margin around 11.5594 s |
| Raise default obstacle to 18 m | Blocked: fuselage reaches its margin around 12.5459 s |
| Narrow the corridor to 1.6 m | Blocked at the starting pose: the main wing does not fit |
| Move runway end to 5 m | Blocked around 1.6326 s: a main wheel remains too low when the aircraft reaches the end |
| Move obstacle to 180–182 m | Incomplete: the recording ends before complete passage |

![A nearer obstacle blocks the unchanged flight and limits replay](assets/finite-obstacle-blocked.jpg)

*A red result is useful: it identifies the problem and stops replay at the last accepted sample. It does not hide the failed scenario or invent a successful flight.*

The three independently integrated climb traces agree on the default site's passage bracket within floating-point time differences, comfortably inside the fixed 0.02 s gate. This checks numerical consistency, not real-aircraft accuracy.

## Use the preview

From the source folder, run `node scripts/serve-climb-preview.mjs`, then open `http://127.0.0.1:4183`.

Four sliders adjust runway-end distance, side-corridor width, obstacle distance and obstacle height. The obstacle remains 2 m deep and 8 m wide, with a 1 cm margin. Changes reassess the same recorded flight in a worker so playback and camera controls remain responsive. They do not change the controller or generate an avoidance path. Red/amber failures stop playback; a failed initial pose disables it. The 15 m height-plane result remains separate from the site result.

Browser checks cover default passage, nearer and taller obstacles, narrow corridor, short runway, unreached obstacle, replay truncation and restoring defaults. No browser console errors were observed. The observed viewport was 678 px wide including its scrollbar, with no horizontal overflow. Screenshots preserve the actual local browser view; this is not a production deployment.

## Reproduce and inspect

```powershell
npm test
node scripts/verify-climb.mjs
node scripts/verify-flight-site.mjs
node scripts/serve-climb-preview.mjs
```

The first verification command regenerates the three flight traces; the second assesses those traces against the site scenarios. [Site verification report](flight-site-verification.json) records expected outcomes, event brackets and source hashes. [Climb report](flight-climb-verification.json) retains its original flight success and source provenance.

Code: `simulation/runtime/flight-site.js`, `simulation/preview/site-worker.js`, `site-presenter.js`, and the existing preview files. Tests: `tests/flight-site.test.mjs`, `tests/site-presenter.test.mjs`. Upstream aircraft tool: [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox).

## Remaining work

The full envelope is still conservative assumed geometry, not a measured detailed skin. The propeller uses a small outer prism approximation; structures remain rigid. Between-frame checks apply to the declared interpolated recording, not unobserved continuous dynamics. The runway rule is a restrictive planning corridor, not a certification standard. General terrain, arbitrary obstacle meshes, real tire-contact footprints, collision response, automatic avoidance, weather/payload acceptance and measured flight validation remain open.

Item 12 now has a defined finite-site acceptance check for the calm trainer. Do not mark the broader real-world clearance problem or all of item 1 complete. Next validate disturbance recovery and broader conditions, then connect accepted scenarios to production controls, force arrows and comparisons. Feather remains deferred.

Subsequent checkpoint: [small disturbance recovery](flight-motion-disturbance-recovery.md). The site checker and current replay are preserved; positive-roll recovery was the next failed acceptance gate. The subsequent [allocation correction](flight-motion-lateral-recovery-fix.md) fixes it and refreshes the calm replay.
