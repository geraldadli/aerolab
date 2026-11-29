# Problem 3 · Flexible flange and backing plate

The 3D check retains the **3.00 mm fillet, 3.20 mm tube setback and 75 mm straight overlap**. It applies **59.84 N** of wing-normal force, **27.61 N·m** of bending and **1.62 N·m** of twist per wing. These are 1.5 times the saved 3.8 g static loads. The aluminum yield reference is **240 MPa**. [Saved attachment loads](trainer-root-attachment.md) · [6061-T6 data](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf)

## Result

**Both flexible-plate cases exceed the aluminum yield reference.**

The [plate thickness sweep](trainer-plate-sweep.md) tests lighter and heavier changes to this baseline.

| 3D support case | Medium mesh peak | Fine mesh peak | Fine mesh face opening |
| --- | ---: | ---: | ---: |
| Entire flange back fixed | 227.59 MPa | 229.20 MPa | — |
| Flexible plates, zero preload | 243.78 MPa | 243.79 MPa | 0.0344 mm |
| Flexible plates, 600 N preload setting | 242.12 MPa | 241.93 MPa | 0.0266 mm |

On the fine mesh the flexible joint raises shoulder stress by **14.59 MPa** with zero preload and **12.73 MPa** with preload relative to the rigid 3D model. Medium and fine meshes agree to about **0.2 MPa** across the flexible cases. The finer model has **34,287 quadratic tetrahedra**. The earlier circular rigid-support model gave **227.29 MPa**. [Fillet sweep](trainer-shoulder.md)

The backing plate deflects by up to **0.0047 mm** without preload or **0.0054 mm** with preload, measured on its rear face. The preloaded run settles at roughly **448–450 N per bolt** before the external load is applied.

The first coarse mesh gave 237.74 MPa without preload and 236.03 MPa with preload. Both refined meshes cross the yield reference. The finite-element values above yield indicate predicted onset of yielding. Post-yield deformation requires a material model for plasticity.

## Model

- The 6061-T6 flange and backing plate are modeled as 3D elastic solids with the original **40 × 36 mm** footprint and **5 mm / 4 mm** thicknesses. Both plates include the four bolt holes, and the integral stub retains its **11.6 mm** diameter.
- The backing can bend between the supported **2 mm bands along its back perimeter**. The bolts are elastic connectors around the four M3 washer footprints. They carry tension and transfer shear at the plane between the plates. The mating faces can separate and carry compression when closed. The calculation credits zero friction.
- The study compares two initial bolt conditions, one with zero preload and one with a spring shortening that represents 600 N per bolt before the assembly deforms. The report records the installed tension after the plates settle.
- The model applies the bend, shear and torque as prescribed loads over the bonding surface. Actual bond behavior, carbon wall flexibility, thread behavior and fuselage support compliance require their own inputs.

The solver checks the applied force and moment and the support reactions on each mesh. Separate analytical cases checked the contact and bolt laws under compression, separation and preload.

## Reproduce

Use the Python environment from the [fillet sweep](trainer-shoulder.md) and run from the AeroLab root. The default SciPy solver uses the same contact equations. To use Intel PARDISO for the sparse solves, install `pypardiso` in that environment and add `--backend mkl`.

```powershell
& ../../work/shoulder-fea-env/Scripts/python.exe simulation/analyze_trainer_flexible_flange.py docs/trainer-flexible-flange-results.json --refined-only
```

[Mesh results and load inputs](trainer-flexible-flange-results.json)
