# Problem 3 trainer structural checkpoint

The 2.15 m / 87.5% trainer still leads the six designs that passed the takeoff checks. A new spar calculation across nine designs preserved that ranking. The joint work now follows the load from the carbon spar through the glue, aluminum joiner, plates and bolts. The glue and the body-side mounting still need measured properties before the joint can be cleared for hardware. [Plain-language catch-up note](trainer-wing-strength-catch-up.md) · [Original flight ranking](trainer-climb-limit-fix.md)

## The spar check across nine designs

At the same **3.8 g** reference load, calculated spar bending stress ranged from **156 to 169 MPa** across the nine designs. All nine stayed below the existing **200 MPa** screening limit for the assumed 14/12 mm carbon tube. That is the catalogue's screening limit at 3.8 g. The original six eligible designs keep the same order, and the three rejected during rotation remain ineligible.

The revised check shapes each wing's load using its chord profile and an elliptical distribution. It relies on the same beam calculation and matches the previous calculation when the load is uniform. For the winning trainer, it predicts **166.3 MPa** and **59.2 mm** upward tip bend. The earlier lifting-line calculation gives **168.4 MPa** and **60.0 mm**. The all-candidate check uses planform geometry only. The earlier lifting-line strip routine failed its force-consistency check on attempted all-candidate runs, so the existing lifting-line study remains the more detailed reference for the winning trainer. The updated screen uses the masses and flight records from the original ranking. [NACA span-load method](https://ntrs.nasa.gov/citations/19930094469) · [Spar data](trainer-candidate-spar-screen-results.json) · [Winner's lifting-line study](trainer-wing-bending.md)

## What the glue has to carry

The aluminum insert and carbon tube can bend and rotate by different amounts. The glue transfers load between them over a **75 mm overlap**, with a nominal **0.20 mm** glue thickness around the insert. The model keeps the **3 mm fillet** and **3.2 mm tube setback**. The tube lip is the end nearest the flange. Pulling across the glue is called **peel**. Sliding along it is **shear**.

| Load case | Peak pull across the glue | Peak combined shear along the glue |
| --- | ---: | ---: |
| Highest of the three sampled departures | 4.2 MPa | 4.0 MPa |
| 3.8 g static reference | 18.9 MPa | 17.8 MPa |
| 1.5 times the 3.8 g load | 28.4 MPa | 26.7 MPa |

The largest modeled pull and combined shear occur at the tube lip. Shear from twist alone peaks at the far end of the insert and reaches **4.4 MPa** at the higher load. Across the chosen stiffness examples, the higher-load estimates range from **19 to 35 MPa** in pull and **16 to 41 MPa** in combined shear. These ranges describe the model's demand under its stiffness assumptions. Pull and shear can peak at different points around the tube.

The layer model balances applied force, bending and twisting and agrees with an independent analytical solution when only radial glue springs are used. It uses illustrative adhesive stiffness, an ideal concentric fit and simplified carbon tubes. The DP420 data sheet reports typical specimen properties. The aluminum-to-carbon surface preparation, the manufactured glue thickness, local separation between carbon layers, and strength under combined pull and shear require data for this joint. [10 half-wing cases and material sensitivity](trainer-bond-transfer-results.json) · [Tubular bond torsion model](https://doi.org/10.1243/0309324011512577) · [Bond failure modes](https://ntrs.nasa.gov/citations/19740012451) · [3M DP420 data sheet](https://multimedia.3m.com/mws/media/2522969O/3m-scotch-weld-epoxy-adhesive-dp420-black.pdf)

## What happened when we fed the glue loads into the aluminum model

We repeated the limiting thickness case from the earlier study for the **7/4 mm** pair, an actual **6.8 mm flange** with a **4.0 mm backing plate** and rigid backing support. The total load stayed at **1.5 times the 3.8 g case**. The glue model changes where the load enters the aluminum. The reference stiffness values are 110 GPa for carbon bending, 5.33 GPa for carbon shear, and an assumed 1.5 GPa for adhesive stiffness.

| Load placement and mesh | Peak stress without preload | Peak stress with 600 N nominal preload |
| --- | ---: | ---: |
| Earlier smooth load placement, shared mesh | 235.22 MPa | 233.85 MPa |
| Concentrated glue loads, shared mesh | 239.72 MPa | 238.39 MPa |
| Concentrated glue loads, fresh mesh | 237.87 MPa | 236.52 MPa |

All four calculations stayed below the **240 MPa** reference. The smallest margin was **0.28 MPa** without preload. The glue model raises stress by **4.51 MPa** without preload and **4.54 MPa** with preload on the same mesh. The two mesh solutions differ by **1.85 MPa** in the zero-preload result. The near-yield result keeps the 7/4 mm joint provisional.

Across the earlier 7/4 mm metal sweep, the backing plate reached **71.2 MPa** against the 240 MPa aluminum reference, and the highest equivalent bolt stress was **133.1 MPa** against its 450 MPa proof-stress reference. The softest modeled mount moved **0.30 mm**. Those results apply to the modeled support and bolt springs. The strength of the actual fuselage mounting depends on how it is built. [Applied glue load reruns](trainer-bond-loaded-flange-results.json) · [Earlier metal sweep](trainer-thicker-plate-sensitivity.md)

## Open checks and the next problem

The trainer's offline structural comparison is recorded. The critical open checks are the bonded joint's strength under bending and twist, how the real carbon tube and fuselage mounting flex, and how the wing skin and ribs share load. Tail, fuselage and landing-gear strength, buckling, and repeat-load and vibration cases are still open. Those checks need the actual geometry, material details, load cases and measurements.

Problem 4 can proceed with the flight-simulation work. Start with repeatable changes in wind speed and direction so gust response can be compared across runs. Carry the structural results as provisional when interpreting those flights.

## Reproduce

Run from the AeroLab root with the existing AeroSandbox Python environment. The flange check also uses the Gmsh, scikit-fem and MKL setup from the thickness sweep. Run the last command again without the final option to generate a fresh mesh. [Reference mesh setup](trainer-plate-sensitivity.md#reproduce)

```powershell
python simulation/screen_trainer_candidate_spars.py docs/trainer-candidate-spar-screen-results.json
python simulation/analyze_trainer_bond_transfer.py docs/trainer-bond-transfer-results.json
python simulation/check_trainer_bond_loaded_flange.py ../../work/p3-glue-shared.json --matched-mesh ../../work/sens-nominal-matched-mesh.npz
```

The study verifies the beam reference, load conservation for every bond case, and exact force and moment transfer into the two flange meshes. The AeroLab regression suite passed **228 tests**.
