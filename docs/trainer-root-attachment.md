# Problem 3 · Trainer root attachment

The **2.15 m / 87.5% trainer’s** illustrative attachment uses a bonded aluminum stub and a four-bolt flange on each wing. The **3.8 g static case governs**. The joiner shoulder reaches **180 MPa** against a **240 MPa** aluminum yield reference, using an assumed 1.5 shoulder-stress multiplier. All three departures put it near **40 MPa**.

The [fillet sweep](trainer-shoulder.md) resolves the shoulder geometry and tests which radii fit the carbon bore.

![Spanwise section of the bonded stub beside the four-bolt flange face.](assets/trainer-root-attachment.png)

## Assumed layout and materials

| Part | Model |
| --- | --- |
| Joiner | Solid **11.6 mm** 6061-T6 aluminum stub with an integral flange. It overlaps the existing **14 × 12 mm** carbon tube by **75 mm**. |
| Bond | DP420-type structural epoxy in the nominal **0.20 mm radial gap**. The model estimates normal and shear traction on the bond. |
| Flange and backing | **40 × 36 mm** face, **5 mm** aluminum flange, **4 mm** aluminum backing plate. The fuselage side is idealized as a rigid support. |
| Fasteners | Four **M3 A2-70** stainless through-bolts per wing on a **28 × 24 mm** pattern, with nuts and washers. The calculation uses **5.03 mm²** thread stress area and **450 MPa** proof stress. |

The aluminum reference is for representative 6061-T6 stock. The adhesive data describe laboratory specimens, so the bond values below are demands for this geometry. [Hydro 6061 data sheet](https://www.hydro.com/globalassets/01-products--services/extruded-profiles/americas/ena-resources/alloy-data-sheets/hydro_2019_data_sheet_6061.pdf) · [Bossard fastener data](https://media.bossard.com/global-en/-/media/bossard-group/website/documents/technical-resources/en/f-021-en.pdf) · [M3 stress area](https://www.jungkum.com/en/tech/a2-strength-grades) · [3M adhesive data](https://www.3m.com/mws/media/66998O/microsoft-word-97106-doc.pdf)

## Four-case comparison

| Case | Joiner shoulder stress (MPa) | Peak bolt tension (N) | Peak bolt stress (MPa) | Peak nominal normal bond traction (MPa) |
| --- | ---: | ---: | ---: | ---: |
| Calm | 40.3 | 86.5 | 17.3 | 0.227 |
| 0.10 m/s from the right | 40.1 | 86.2 | 17.2 | 0.226 |
| 0.10 m/s from the left | 40.4 | 86.8 | 17.4 | 0.228 |
| 3.8 g static | 180.5 | 387.6 | 77.5 | 1.019 |

The table reports the larger value from the two wings for each column. The 3.8 g case also gives **23.2 N** peak bolt shear, **98.0 MPa** nominal flange-strip bending stress, **1.93 MPa** backing-hole bearing stress, and **0.068 MPa** nominal torsional bond shear. The flange result is sensitive to how much of the plate shares the load.

At **1.5 times the 3.8 g case load**, the shoulder estimate rises to **271 MPa**, above the aluminum reference. At the original 3.8 g load, doubling the smooth-shaft stress to represent a sharper shoulder puts the estimate at **241 MPa**. The change in diameter where the stub meets the flange is the most sensitive metal detail in this model.

## How the load travels

The saved wing force, bending moment and twist torque enter each joiner at the fuselage-side station, 60 mm from the centerline. A simple distributed bond traction transmits those loads along the overlap. One bolt row carries the pull from bending and the opposite side of the flange carries compression. The bolts share the direct force and react to twist through in-plane shear, with zero friction credited. [Saved root loads](trainer-wing-twist.md) · [NASA fastener design manual](https://ntrs.nasa.gov/citations/19900009424)

The calculations screen the metal parts and estimate what the carbon-to-aluminum bond has to carry. Capacity still depends on real shoulder geometry, bond-end peel and carbon wall behavior, flange flex and bolt prying, and how the backing plate transfers load into the fuselage. The saved departure loads represent the original trainer and its three peak-aircraft-load snapshots. This offline check applies those loads directly to the example hardware.

## Verification and reproduction

The calculation checks force and moment balance for the bond and bolt group. Separate analytical cases verify direct shear split, bending tension and pure torque. Both left and right wings were evaluated in each of the four cases, with identical results for the symmetric static load.

```powershell
& ../../work/aerosandbox-env/Scripts/python.exe simulation/analyze_trainer_root_attachment.py docs/trainer-root-attachment-results.json docs/assets/trainer-root-attachment.png
```

[Full results and assumptions](trainer-root-attachment-results.json)
