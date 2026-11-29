# Problem 3 · Plate thickness and support sensitivity

All refined cases stayed below the aluminum yield reference in both preload settings. The smallest refined margin was **1.68 MPa**, from the **5.8 mm flange / 4.0 mm backing** pair with rigid support and zero preload. The screening mesh flagged yielding for that thickness. Both fine-mesh approaches put it below yield.

The starting point is the **6 mm flange / 4 mm backing** pair, with a **2.48 MPa** margin to the 240 MPa aluminum reference on the earlier fine mesh. The study uses the same **3 mm fillet, 3.2 mm setback, 75 mm overlap and 1.5× the 3.8 g load**. Every condition uses the original zero and preloaded bolt settings. [Thickness sweep](trainer-plate-sweep.md) · [6061-T6 yield reference](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf)

## Sensitivity inputs

- **Plate thickness.** The study uses an illustrative ±0.2 mm excursion around the nominal thicknesses. It tests one plate thinner at a time plus paired thinner and thicker plates. These are scenario dimensions for the check.
- **Backing stiffness.** The rigid reference fixes the backing along its 2 mm rear perimeter band. The variable support retains in-plane restraint and uses distributed normal springs over the same **288 mm²** band. The tested stiffnesses are **30, 100 and 1,000 N/mm³** of support area. For illustration, these correspond to 30, 100 and 1,000 MPa elastic moduli for a uniform 1 mm layer loaded in its normal direction. The springs can carry both tension and compression. Actual support properties require measurement.
- **Yield comparison.** Each row uses the highest sampled von Mises stress at the fillet and inside the joiner, flange and backing plate. The recorded margin is 240 MPa minus that peak. Bolt preload is applied before the external load, so the installed tension can change slightly with the plate and support settings.

The solver checks the total applied load, the reactions at the support and the contact equilibrium. A separate calculation verified the spring footprint and its reaction for an imposed displacement.

## Screening mesh

| Flange / backing | Normal support stiffness (N/mm³) | Zero preload | Preloaded |
| --- | ---: | ---: | ---: |
| 6.0 / 4.0 mm | 1,000 | 235.51 MPa | 233.86 MPa |
| 6.0 / 4.0 mm | 100 | 233.98 MPa | 232.58 MPa |
| 6.0 / 4.0 mm | 30 | 233.75 MPa | 232.40 MPa |
| 5.8 / 4.0 mm | Rigid | 244.62 MPa | 242.84 MPa |
| 6.0 / 3.8 mm | Rigid | 238.93 MPa | 237.25 MPa |
| 5.8 / 3.8 mm | Rigid | 241.61 MPa | 239.79 MPa |
| 5.8 / 3.8 mm | 100 | 237.61 MPa | 236.07 MPa |
| 6.2 / 4.2 mm | Rigid | 239.67 MPa | 237.85 MPa |
| 6.2 / 4.2 mm | 100 | 236.24 MPa | 234.63 MPa |

The 5.8/4 mm pair crossed the reference on this mesh. An independently generated fine mesh gave 237.95 MPa without preload and 235.97 MPa with preload. To compare thickness at the same fillet sampling points, the follow-up uses one nominal fine mesh. Only the axial plate coordinates move. The fillet coordinates, tetrahedron connectivity and in-plane restraint footprint stay fixed. The code checks that the morph preserves orientation and limits volume distortion.

## Independently remeshed fine checks

| Flange / backing | Normal support stiffness (N/mm³) | Zero preload | Preloaded |
| --- | ---: | ---: | ---: |
| 6.0 / 4.0 mm | Rigid | 237.52 MPa | 235.45 MPa |
| 6.0 / 4.0 mm | 30 | 233.08 MPa | 231.33 MPa |
| 5.8 / 4.0 mm | Rigid | 237.95 MPa | 235.97 MPa |
| 5.8 / 3.8 mm | 100 | 233.65 MPa | 232.41 MPa |

With the nominal plate dimensions, the same fine mesh gives **4.44 MPa** lower zero-preload peak stress at **30 N/mm³** than at the rigid support. The edge support moves up to **0.298 mm** and the maximum joint opening increases from **0.027 mm to 0.036 mm**. The two quantities describe different movements. At **100 N/mm³** the paired thinner plates move up to **0.093 mm** at the support.

## Thickness changes on one fine mesh

| Flange / backing, rigid support | Zero preload | Preloaded | Minimum margin |
| --- | ---: | ---: | ---: |
| 6.0 / 4.0 mm | 237.46 MPa | 235.86 MPa | 2.54 MPa |
| 5.8 / 4.0 mm | 238.32 MPa | 236.51 MPa | 1.68 MPa |
| 5.8 / 3.8 mm | 238.29 MPa | 236.49 MPa | 1.71 MPa |

With the same fine mesh, thinning the flange by **0.2 mm** increases the governing peak by **0.87 MPa**. This is a deterministic comparison for the modeled loads, spring footprint and thickness samples. The screening-to-fine change is larger than the residual yield margin, so the finer checks matter for classification at this load.

## Reproduce

Use the same Python environment as the [thickness study](trainer-plate-sweep.md). The command takes flange and backing thickness in millimeters, then the output path and the support settings. Append `--fine` for the finer mesh.

```powershell
& ../../work/shoulder-fea-env/Scripts/python.exe simulation/check_trainer_plate_sensitivity.py 6 4 ../../work/sens-nominal.json 1000 100 30
```

To compare thicknesses on one fine mesh, create a reference mesh and pass its path to each case.

```powershell
$env:PYTHONPATH = (Resolve-Path simulation).Path
& ../../work/shoulder-fea-env/Scripts/python.exe -c "from pathlib import Path; from check_trainer_plate_sensitivity import save_reference_mesh; save_reference_mesh(Path('../../work/sens-nominal-matched-mesh.npz'), 2)"
& ../../work/shoulder-fea-env/Scripts/python.exe simulation/check_trainer_plate_sensitivity.py 5.8 4 ../../work/sens-matched-thin.json rigid --fine --matched-mesh ../../work/sens-nominal-matched-mesh.npz
```

[Full loads, support travel and mesh results](trainer-plate-sensitivity-results.json)
