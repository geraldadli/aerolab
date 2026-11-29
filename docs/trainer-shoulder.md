# Problem 3 · Joiner shoulder fillet

The **3.00 mm fillet with a 3.20 mm tube setback** is the only tested option below the **240 MPa** aluminum reference in both static comparisons. It gives **151.5 MPa** at the saved 3.8 g load and **227.3 MPa** at 1.5 times that load. It clears the existing bore without cutting the carbon wall. [6061-T6 reference](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf)

The follow-up with [flexible flange and backing plates](trainer-flexible-flange.md) exceeds yield at the higher load.

![Shoulder stress falls as the fillet radius increases. The 3 mm fillet falls below the material reference for both static comparisons.](assets/trainer-shoulder.png)

| Fillet radius | Tube setback | Nominal radial clearance at tube lip | Worst of three departures | 3.8 g static | 1.5× static |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.05 mm | Flush | 0.15 mm | 141.9 MPa | 633.6 MPa | 950.4 MPa |
| 0.10 mm | Flush | 0.10 mm | 106.1 MPa | 473.7 MPa | 710.5 MPa |
| 0.15 mm | Flush | 0.05 mm | 89.8 MPa | 401.0 MPa | 601.5 MPa |
| 0.60 mm | 0.80 mm | 0.20 mm | 53.2 MPa | 237.8 MPa | 356.6 MPa |
| 1.20 mm | 1.40 mm | 0.20 mm | 42.7 MPa | 190.5 MPa | 285.8 MPa |
| 2.00 mm | 2.20 mm | 0.20 mm | 37.1 MPa | 165.8 MPa | 248.8 MPa |
| **3.00 mm** | **3.20 mm** | **0.20 mm** | **33.9 MPa** | **151.5 MPa** | **227.3 MPa** |

The **12 mm bore and 11.6 mm stub** give a flush shoulder only **0.20 mm of radial room**. In an illustrative tight-fit case with an **11.80 mm bore and 11.62 mm stub**, the **0.10 mm and 0.15 mm flush fillets interfere** and the **0.05 mm** fillet leaves **0.04 mm** radial clearance. The setback designs place the square tube end past the fillet, leaving **0.09 mm** radial clearance in that same example. These are concentric geometric clearances. The actual tube and stub tolerances and bondline thickness still need measurement.

The 3 mm option keeps **75 mm of straight bonded overlap** by extending the stub to **78.2 mm from the flange face**. The bending and torsion loads still enter at the same modeled fuselage station.

## Model and verification

The local elastic finite-element model resolves the round shoulder and a **36 mm circular proxy** for the earlier **40 × 36 × 5 mm** flange, with its back face fixed. It uses **69 GPa** Young’s modulus and **0.33** Poisson ratio. The model applies the saved calm, left-wind, right-wind and 3.8 g loads through distributed normal and torsional loads over the straight bond. Both wings are evaluated for every case. [Saved attachment loads](trainer-root-attachment.md)

The model recovers the exact straight-shaft solutions for pure bending and torsion and checks reaction force and moment balance. The three meshes per option put the largest fine-to-medium change in peak stress at **0.23%**. Values above yield are elastic predictions that flag yielding. The **12.7 MPa** gap to yield in the 3 mm option’s 1.5× case is specific to the modeled shoulder and rigid support. Bolt-hole flexibility, bond-end peel, carbon wall behavior and the actual manufactured fillet remain outside this local check.

## Reproduce

From the AeroLab root, a separate Python 3.12 environment keeps the shoulder solver dependencies with this study.

```powershell
python -m venv ../../work/shoulder-fea-env
& ../../work/shoulder-fea-env/Scripts/python.exe -m pip install gmsh==4.13.1 scikit-fem==11.0.0 scipy==1.18.1 numpy==2.5.5 matplotlib==3.11.2
& ../../work/shoulder-fea-env/Scripts/python.exe simulation/analyze_trainer_shoulder.py docs/trainer-shoulder-results.json docs/assets/trainer-shoulder.png
```

[All wind cases, mesh results, and geometry inputs](trainer-shoulder-results.json)
