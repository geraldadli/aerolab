# Problem 3 · Wing loads and spar bending

The **2.15 m / 87.5% trainer** put about **56% of each half-wing’s aerodynamic load on its inner half**. At the largest sampled aircraft load in each departure, the left spar tip rose about **13 mm** and bending stress reached its maximum at the root.

![Air load falls toward the tip, and the spar bends farther from the root.](assets/trainer-wing-bending.png)

| Departure | Peak sampled aircraft load | Wing air load, left / right | Root bending moment, left / right | Upward tip bend, left / right |
| --- | ---: | ---: | ---: | ---: |
| Calm | 1.19 g | 13.23 / 12.98 N | 4.67 / 4.48 N·m | 13.18 / 12.55 mm |
| 0.10 m/s from the right | 1.19 g | 13.19 / 13.02 N | 4.66 / 4.50 N·m | 13.14 / 12.59 mm |
| 0.10 m/s from the left | 1.19 g | 13.27 / 12.94 N | 4.69 / 4.47 N·m | 13.22 / 12.50 mm |

The largest calculated root stress across these snapshots was **37.8 MPa**. The sampled aircraft load peaked at **2.87 s** in each departure. The three cases come from the same accepted offline trajectories used for the trainer ranking. Each row represents the peak sampled aircraft load, so a maximum over all wing-load or structural-response histories is a separate check. [Trainer ranking](trainer-climb-limit-fix.md)

## The 3.8 g reference

| Load shape | Root bending moment | Root bending stress | Upward spar-tip bend |
| --- | ---: | ---: | ---: |
| Distributed across wing strips | 20.88 N·m | 168.4 MPa | 60.0 mm |
| Earlier uniform-load calculation | 22.87 N·m | 184.5 MPa | 69.4 mm |

Both references put **85.0 N** on the wing and omit wing-mass relief for the comparison. The distributed case mirrors the average calm departure profile and scales its total to the original 3.8 g reference load. The distribution moves force closer to the centerline, reducing its leverage at the root. This is a static comparison with the earlier screen.

## What the calculation uses

- **Air loads.** AeroSandbox’s lifting-line model divides the actual trainer geometry into 128 strips per half-wing and gives their relative loads. The whole wing load matches the flight solver’s aerodynamic force after using AeroBuildup to separate the main wing from the rest of the aircraft. This scaled the raw main-wing estimate from about 24.05 N to 26.21 N. [Pinned AeroSandbox solver](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py)
- **Bending load.** The departure calculation subtracts the load needed to accelerate the wing’s own assumed 0.591 kg, spread uniformly along the span. Each half of the 14 mm outer / 12 mm inner tube is treated as fixed at the centerline and free at the tip. All spar deformation is calculated after the rigid flight simulation.
- **Stiffness.** The reference uses **110 GPa** bending modulus from a supplier that lists the same tube dimensions. The trainer’s actual tube layup and joint stiffness are unmeasured. As a sensitivity check, using **64 GPa** as an effective modulus raises the largest departure bend to **22.7 mm**. That lower value is a second supplier’s typical axial tensile modulus, used here as a stiffness comparison. [Fibrolux flexural data](https://fibrolux.com/en/products/grp-profiles/carbon-profiles/pultruded-carbon.html) · [Easy Composites axial data](https://media.easycomposites.co.uk/datasheets/EC-TDS-Carbon-Fibre-Woven-Finish-Tube.pdf)
- **Checks.** The beam matches the standard uniform-load solution for shear, bending moment, and deflection and reproduces the catalogue’s 184.5 MPa result. Across the three departures, doubling the strip count from 64 to 128 per half changed root bending moment by at most **0.011 N·m**. The largest tip bend change was about **0.023 mm**.

The root force and bending results feed the [wing twist and root attachment study](trainer-wing-twist.md).

## Reproduce

Run from the AeroLab root using the pinned Python environment and the winning candidate’s existing aerodynamic tables.

```powershell
node scripts/capture-trainer-wing-loads.mjs ../../work/trainer-span-search ../../work/trainer-wing-load-snapshots.json
& ../../work/aerosandbox-env/Scripts/python.exe simulation/analyze_trainer_wing_bending.py ../../work/trainer-wing-load-snapshots.json docs/trainer-wing-bending-results.json docs/assets/trainer-wing-bending.png
```

[Strip loads, beam results and assumptions](trainer-wing-bending-results.json)
