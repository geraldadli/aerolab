# Problem 3 · Thicker flange sensitivity

The **6.5 mm flange / 4.0 mm backing** is the lightest pair that improves the worst modeled yield margin in both preload cases on one shared fine mesh. The **7.0 / 4.0 mm** pair also improves both margins when the critical thickness case for each pair is meshed independently. It adds **3.79 g** across both roots compared with the 6.5 / 4.0 mm pair.

## Worst margin on the shared fine mesh

| Nominal flange / backing | Added plate mass across both roots vs 6.0 / 4.0 mm | Zero preload | 600 N nominal preload |
| --- | ---: | ---: | ---: |
| 6.0 / 4.0 mm, previous refined result | 0.00 g | 1.68 MPa | 3.49 MPa |
| **6.5 / 4.0 mm** | **3.79 g** | **3.52 MPa** | **5.00 MPa** |
| 7.0 / 4.0 mm | 7.58 g | 4.78 MPa | 6.15 MPa |

The flange thinned by 0.2 mm with a 4.0 mm backing and rigid support governed both preload cases for both candidates. The 6.5 / 4.0 mm pair gains **1.85 MPa** without preload and **1.51 MPa** at the preloaded setting on the shared mesh. All 40 load cases for the two candidates stayed below the 240 MPa aluminum yield reference. Plate mass uses the net plate footprint and 2.70 g/cm³ aluminum density. [Previous sensitivity study](trainer-plate-sensitivity.md) · [6061-T6 yield reference](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf) · [6061 plate density](https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1015/Kaiser_Aluminum_6061_Sheet_Coil_and_Plate.pdf)

## Independent fine-mesh check at the limiting thickness

| Actual flange / backing, rigid support | Zero preload | 600 N nominal preload |
| --- | ---: | ---: |
| 5.8 / 4.0 mm, previous baseline check | 2.05 MPa | 4.03 MPa |
| 6.3 / 4.0 mm, from the 6.5 / 4.0 mm pair | 2.31 MPa | 3.79 MPa |
| **6.8 / 4.0 mm, from the 7.0 / 4.0 mm pair** | **3.24 MPa** | **4.58 MPa** |

The 6.3 mm flange stayed below yield, with a preloaded margin **0.24 MPa lower** than the previous independently meshed baseline. The 6.8 mm flange improved the two independent margins by approximately **1.20 MPa** and **0.54 MPa**. The fresh meshes use different fillet sampling points, so these gains are sensitive to how the peak is sampled.

## Settings and reproduction

The 2.15 m / 87.5% trainer keeps the **3 mm fillet, 3.2 mm tube setback, 75 mm bond overlap, and 1.5× the 3.8 g static load**. For each candidate, nominal thickness runs with rigid support and **1,000, 100 and 30 N/mm³** normal spring support. The sweep repeats the thinner flange alone, thinner backing alone, and both thinner or both thicker by 0.2 mm with rigid support. The paired thinner and thicker plates also run with **100 N/mm³** support. Both bolt settings run in every case.

All sweep cases use the previous 35,508-element reference mesh with identical fillet coordinates. The two independent checks rebuild the geometry at the same fine mesh size settings. The solver verifies force and moment balance and records the highest sampled aluminum stress across the shoulder, joiner and backing plate.

Reuse the Python dependencies and shared reference mesh from the previous study. This repeats the critical case for the 6.5 mm option. Omit the final option and its path to generate a fresh mesh. [Reference mesh setup](trainer-plate-sensitivity.md#reproduce)

```powershell
python simulation/check_trainer_plate_sensitivity.py 6.3 4 ../../work/thicker-65-f.json rigid --fine --matched-mesh ../../work/sens-nominal-matched-mesh.npz
```

[Full results and run provenance](trainer-thicker-plate-sensitivity-results.json)
