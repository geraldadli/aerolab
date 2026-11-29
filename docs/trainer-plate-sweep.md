# Problem 3 · Flange and backing plate thickness

The lightest passing pair in the tested set is a **6 mm flange and 4 mm backing plate**. It adds **3.79 g per root** or **7.58 g for both roots** compared with the 5/4 mm baseline. The fine mesh gives **237.52 MPa** without preload and **235.45 MPa** with preload against the **240 MPa** aluminum reference.

The [thickness and support sensitivity study](trainer-plate-sensitivity.md) tests how the yield margin changes around this pair.

The study keeps the **3 mm fillet, 3.2 mm tube setback and 75 mm bonded overlap**. It reuses the saved **1.5× the 3.8 g static load**, applied per wing as **59.84 N** of wing-normal force, **27.61 N·m** of bending and **1.62 N·m** of twist. The two bolt cases use the same zero and 600 N nominal preload settings as the earlier flexible-joint model. [Flexible-joint baseline](trainer-flexible-flange.md)

The aluminum limit is **240 MPa**. The comparison checks the highest sampled von Mises stress at the fillet, inside the joiner and flange, and inside the backing plate. The joint uses compression-only face contact and bolt springs with zero friction credit and support along the backing perimeter. Changing plate thickness changes bolt grip length and the installed force produced by the preloaded setting. [6061-T6 yield reference](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf)

Mass uses the **40 × 36 mm** footprint after subtracting the four **3.4 mm bolt holes**, with **2.70 g/cm³** aluminum density. It covers the two plates at each root. Stub and fastener mass are outside this plate-mass comparison. [6061 plate density](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1015/Kaiser_Aluminum_6061_Sheet_Coil_and_Plate.pdf)

## Screening results

| Flange / backing | Added plate mass per root | Zero preload | Preloaded |
| --- | ---: | ---: | ---: |
| 5.0 / 4.5 mm | 1.89 g | 243.01 MPa | 241.18 MPa |
| 5.5 / 4.0 mm | 1.89 g | 243.31 MPa | 241.46 MPa |
| 5.0 / 5.0 mm | 3.79 g | 243.18 MPa | 241.32 MPa |
| 5.5 / 4.5 mm | 3.79 g | 244.47 MPa | 242.60 MPa |
| 6.0 / 4.0 mm | 3.79 g | 237.40 MPa | 235.76 MPa |
| 5.0 / 6.0 mm | 7.58 g | 243.50 MPa | 241.58 MPa |
| 6.0 / 5.0 mm | 7.58 g | 241.98 MPa | 240.18 MPa |
| 7.0 / 4.0 mm | 7.58 g | 237.09 MPa | 235.53 MPa |

The shoulder governs all eight screening comparisons. Thickening just the backing has little effect in the tested range. The 7 mm flange carries more mass than the 6 mm flange for a small stress reduction on the screening mesh.

## Fine-mesh result for the 6/4 mm pair

| Condition | Shoulder | Joiner and flange interior | Backing interior | Joint opening |
| --- | ---: | ---: | ---: | ---: |
| Zero preload | 237.52 MPa | 229.90 MPa | 64.07 MPa | 0.0266 mm |
| Preloaded | 235.45 MPa | 227.88 MPa | 70.45 MPa | 0.0193 mm |

The preloaded case settles at **454–456 N per bolt** before the external load is applied. Both meshes give the same yield classification for the 6/4 mm pair, with a maximum peak-stress change of **0.32 MPa**. The governing margin is **2.48 MPa** for the modeled support and contact conditions.

The two lighter pairs also ran on the fine mesh. Both exceeded the reference without preload.

| Flange / backing | Added plate mass per root | Zero preload | Preloaded |
| --- | ---: | ---: | ---: |
| 5.0 / 4.5 mm | 1.89 g | 241.87 MPa | 239.87 MPa |
| 5.5 / 4.0 mm | 1.89 g | 241.63 MPa | 239.55 MPa |

## Reproduce

From AeroLab, use the flexible-joint Python environment with Gmsh, scikit-fem and `pypardiso` installed. The command takes flange thickness, then backing thickness, both in millimeters. Append `--fine` to repeat the case on the finer mesh.

```powershell
& ../../work/shoulder-fea-env/Scripts/python.exe simulation/sweep_trainer_plate_thickness.py 6 4 ../../work/plate-6-4.json
```

[Full mesh results and mass ranking](trainer-plate-sweep-results.json)
