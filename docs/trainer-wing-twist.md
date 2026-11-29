# Problem 3 · Wing twist and root attachment

The **2.15 m / 87.5% trainer** develops about **0.78° of nose-down spar twist** in each sampled departure. The **3.8 g static reference** gives **3.19°**. Each value is measured from the modeled fuselage-side root to the wingtip.

![The three departure twist curves nearly overlap. The 3.8 g static case twists more and carries substantially larger bending and twisting moments at the root.](assets/trainer-wing-twist.png)

| Case | Root force (N) | Root bending (N·m) | Root twisting (N·m) | Nose-down tip twist |
| --- | ---: | ---: | ---: | ---: |
| Calm | 9.16 | 4.11 | 0.265 | 0.778° |
| 0.10 m/s from the right | 9.12 | 4.09 | 0.265 | 0.778° |
| 0.10 m/s from the left | 9.20 | 4.12 | 0.265 | 0.779° |
| 3.8 g static | 39.89 | 18.41 | 1.082 | 3.191° |

Each column gives the larger magnitude across the two wings. The departure cases reuse the 2.87 s peak-aircraft-load snapshots and all 128 saved load strips per half-wing. The static case mirrors the average calm profile, scales it to the same 85.0 N used in the bending comparison, and scales the airfoil pitching moments by the same factor. It uses zero inertial relief. [Saved bending study](trainer-wing-bending.md)

## What twists the wing

The NACA 2412 sections generate a nose-down moment. Lift acts near one-quarter of the chord in this model, ahead of the assumed spar at **30% chord**, and offsets part of that moment. In the calm left wing, the section moments contribute **0.50 N·m nose-down**, and the lift offset plus wing inertia contribute **0.23 N·m nose-up**. The model keeps the earlier wing mass and infers a local mass position near **38% chord**. The calculation uses the projected span and wing-normal loads. [AeroSandbox source](https://github.com/peterdsharpe/AeroSandbox/blob/v4.2.10/aerosandbox/aerodynamics/aero_3D/lifting_line.py)

The **14 × 12 mm tube** uses **5.33 GPa** as an illustrative shear modulus, based on a published carbon-fiber/epoxy coupon study. Using **3–8 GPa** as a sensitivity sweep puts static tip twist at **2.13–5.67°**. With the baseline modulus, changing only the modeled spar position from 25% to 35% chord changes static twist from **4.63° to 1.75°**. These numbers reflect stiffness and geometry choices for the isolated spar. [Material study](https://doi.org/10.3390/cryst12060850) · [Circular shaft torsion](https://mechref.engr.illinois.edu/sol/torsion.html)

## What the root has to carry

The root is taken at the assumed fuselage side, **60 mm from the centerline**. The forces in the table are those passed into the interface by the wing outside that station. The earlier bending study reports at the centerline, which gives the outer loads a longer lever. In the symmetric 3.8 g case, the two outer wings together pass **79.78 N** of wing-normal force and **2.16 N·m** of nose-down torque into the root region.

The first calculation holds the root fixed. Giving it an example pitch stiffness of **100 N·m/rad** adds **0.15°** at departure and **0.62°** in the static case. Actual joint stiffness and load capacity require the joiner geometry, fastener and bond details, and material or test data. Skin and rib restraint and aerodynamic changes caused by twist also remain open.

The saved loads feed the [bonded joiner and bolted flange study](trainer-root-attachment.md).

## Verification and reproduction

The calculation matches the analytical twist of a shaft under uniform distributed torque and reproduces the earlier centerline bending reactions. The reconstructed section forces and moments reproduce the lifting-line solver’s total moment. With the same saved lift distribution, refining from 64 to 128 pitching-moment strips per half-wing changed tip twist by at most **0.0011°** and root torque by at most **0.0015 N·m**.

```powershell
& ../../work/aerosandbox-env/Scripts/python.exe simulation/analyze_trainer_wing_twist.py docs/trainer-wing-twist-results.json docs/assets/trainer-wing-twist.png
```

[Full per-wing loads, twist curves, and sensitivities](trainer-wing-twist-results.json)
