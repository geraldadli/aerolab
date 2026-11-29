# Finite obstacle and runway contract

17 November 2026. This checks the existing calm-air flight against a defined site. It changes neither the controller nor its computed trajectory. The public simulator remains unchanged.

## The three questions

| Check | Pass condition |
| --- | --- |
| Finite obstacle | No component touches the obstacle plus its margin throughout the assessed motion. The entire aircraft must subsequently pass the far face. Reaching 15 m with the CG, or only getting the nose past, is insufficient. |
| Side corridor | Every component stays between the two side boundaries throughout the checked flight. This includes wings and tail, not just wheels or the CG. |
| Runway end | Before any component reaches the departure-end plane, the lowest point of the entire aircraft must be at least 0.05 m above the runway. Complete departure is recorded only after the last component passes that plane. |

The entire aircraft must also remain beyond the runway's start boundary. The side corridor continues past the runway end for the duration of this trace. These are explicit, conservative planning rules, not regulatory runway-clearance criteria. A physical aircraft can sometimes overhang pavement safely; this checker deliberately requires its full width to fit the declared corridor.

Default coordinates use the existing forward/right/down world frame and the runway surface at z=0:

| Setting | Default |
| --- | --- |
| Runway start / departure end | x = −2 m / 160 m, relative to initial CG x=0 |
| Runway and departure corridor width | 6 m, y = −3…+3 m |
| Obstacle near / far face | x = 165…167 m |
| Obstacle width / height | 8 m / 15 m; y = −4…+4 m, z = −15…0 m |
| Obstacle margin | Expand each face by 0.01 m |
| Swept-event bracket tolerance | 0.0001 s |

The obstacle is a solid, axis-aligned finite box. Multiple boxes are supported in the calculation; the preview presents one obstacle with fixed width/depth and adjustable distance/height. Passing beside a finite obstacle is valid if the aircraft also stays inside the side corridor. The calculation does not command avoidance.

## Full aircraft bounds

All eleven components from the [climb envelope](flight-climb-contract.md) participate: three wing/tail boxes, fuselage, swept propeller, three wheel spheres and three strut boxes. Bounds are conservative and rigid; they are not the measured outer skin of a real aircraft.

Boxes retain their full orientation and use a separating-axis test against the obstacle. Wheel spheres use sphere-to-box distance. The finite-thickness propeller disk is enclosed in a 32-sided prism, including its entire swept disk. Its maximum radial excess is approximately 0.738 mm. A near miss inside that additional bound can be rejected; there is no claim of blade-phase clearance.

Boundary tests use the extrema of every transformed component. The runway-end test combines the foremost component and the lowest component, which need not be the same part. A nose crossing while a main wheel remains on the ground therefore cannot pass.

## Checking between samples

Endpoint checks alone can miss a thin obstacle or a wingtip sweeping into a boundary. The assessor defines motion between samples as linear CG translation and the shortest quaternion rotation. Sample gaps must be positive and no greater than 0.1 s; the existing recording uses 0.01 s.

For each component, its endpoint bounding boxes are expanded by `2 R sin(θ/4)`, where R bounds its distance from the CG and θ is the orientation change. This encloses the interpolated sweep: the triangle inequality and sine concavity bound the deviation of a rotating point from the chord between its endpoints. Translation adds no deviation because it is linear. If those bounds separate from the site, the interval is clear. Otherwise the interval is split and rechecked, earliest first.

At the configured time tolerance, a sampled envelope contact is reported as contact with the declared margin. If swept bounds still overlap but no tested pose establishes contact, the result is **unresolved**, never green. A bracket locates the earliest blocked interval; it is not an exact physical impact time. No contact response, bounce, damage or post-impact trajectory is calculated.

These guarantees apply to the declared interpolated path. They do not prove what the continuous flight equations would do between output samples. Tests compare site results across the three independently integrated climb traces and separately exercise translation/rotation between clear endpoints.

## Result and replay rules

- **Passed:** source flight succeeded, the entire supplied trace clears every site check, complete runway departure is recorded, and every obstacle has been passed from a recorded approach entirely before its near face.
- **Blocked:** envelope contact, boundary violation or unresolved sweep. Show the component, obstacle/boundary and event bracket. Playback stops at the last fully accepted recorded sample. An invalid initial pose disables playback.
- **Incomplete:** no detected site failure, but the source flight failed or was not explicitly accepted, an obstacle remains unpassed, or no complete approach/departure was recorded. No green pass.

The previous height-plane success remains separate from site acceptance. Moving an obstacle beyond the end of the recording must produce an incomplete site check even if the aircraft already exceeded 15 m.

## Numerical acceptance

Analytical fixtures cover box translation through a thin wall, sphere motion near corners, exact tangent contact, rigid rotation through an obstacle and a side boundary, and shortest-arc quaternion sign equivalence. Fixtures also isolate wing, tail, fuselage, propeller and wheel contacts. Unknown/nonfinite geometry settings, reversed time and overly sparse traces reject explicitly.

The recorded trainer must pass the default site at airborne steps 2.5, 1.25 and 0.625 ms. The maximum permitted difference in the far-face passage bracket's upper time is 0.02 s. Nearer/taller obstacles, short runway and narrow corridor must block; an unreached obstacle must remain incomplete. Existing flight/regression tests remain required.

Source: `simulation/runtime/flight-site.js`; [AeroSandbox upstream](https://github.com/peterdsharpe/AeroSandbox). No new aerodynamic dataset, mass model or measured validation is introduced.
