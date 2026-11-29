# Problem 3 trainer wing strength catch-up note

We started by asking how much the trainer’s wing bends. That led to a more specific question. Can the joint that connects the wing to the aircraft body carry the forces the wing passes into it? For the 2.15 m trainer, **7 mm flange / 4 mm backing plate** is the current candidate for that joint. It was the lightest tested pair whose yield margin improved in both bolt settings on the shared mesh and on the separate check of the most demanding case. [Latest comparison](trainer-thicker-plate-sensitivity.md)

## Follow the load from the wing into the body

Air pushes up on the wing. That force bends and twists the **spar**, the carbon tube that acts as the wing’s main beam. At the **wing root**, where the wing meets the body, a short aluminum **joiner** fits inside the carbon tube. The glue transfers the load to the joiner. Its flat **flange** bolts to a **backing plate** on the body side, spreading the load into the body.

![Original joint sketch showing the carbon spar tube, the aluminum joiner inside it, and the four bolt holes on the flange.](assets/trainer-root-attachment.png)

The sketch shows the original layout. In the later version, the **fillet** is the rounded corner where the aluminum joiner widens into the flange. The **setback** is the gap along the joiner between the flange face and the end of the carbon tube. It gives the rounded corner room. The **bond overlap** is the length the tube and joiner share along the glued section. [Joint layout](trainer-root-attachment.md) · [Fillet and tube fit](trainer-shoulder.md)

## How the design changed

1. **We mapped the load across the wing.** A little over half of each half-wing’s air load was on its inner half. In the three sampled takeoffs, the spar tip bent upward about **13 mm** and twisted nose-down about **0.8°**. Under the heavier static reference load, the simplified spar model gave about **60 mm** of bend and **3.2°** of twist. [Wing bending](trainer-wing-bending.md) · [Wing twist](trainer-wing-twist.md)
2. **We followed the load through the attachment.** The aluminum shoulder, where the round joiner widens into the flat flange, had the highest modeled stress in the joint. A **3 mm fillet** lowered that stress. Moving the tube end back **3.2 mm** made room for it while keeping **75 mm** of straight glued overlap. [Root attachment](trainer-root-attachment.md) · [Fillet study](trainer-shoulder.md)
3. **We let the plates flex.** Once the model allowed the original **5 mm flange and 4 mm backing plate** to bend and pull apart slightly, the shoulder went above the aluminum yield reference at the higher test load. A **6/4 mm** pair brought it below yield, with only **1.68 MPa** left in its tightest refined case. That prompted the **6.5/4 mm** and **7/4 mm** checks. [Flexible joint](trainer-flexible-flange.md) · [Plate thickness sweep](trainer-plate-sweep.md) · [Thickness and support variations](trainer-plate-sensitivity.md)

## How to read the latest result

| Term | What it means here |
| --- | --- |
| **3.8 g static case** | A steady reference case representing a load of **3.8 times the aircraft’s weight**. The latest joint checks multiplied the resulting forces and bending and twisting loads by **1.5**. |
| **Bolt preload** | The clamping force from tightening a bolt before the wing load arrives. The model compares zero preload with a nominal **600 N per bolt** setting. |
| **Support stiffness** | How much the body-side support resists movement behind the backing plate. The sweep tries a fixed support and supports that give by different amounts. |
| **Yield margin** | How far the peak stress is below the point where the aluminum starts deforming permanently. Stress measures how concentrated the load is in the material. A peak of **237 MPa** against a **240 MPa** reference leaves **3 MPa**. |
| **Mesh** | The small pieces the computer divides the joint into for the calculation. A shared mesh samples the same spots around the rounded corner. A fresh mesh checks how much the peak changes when the calculation samples different spots. [NASA explanation of mesh refinement](https://ntrs.nasa.gov/citations/20160007808) |

Both thicker pairs stayed below the aluminum reference across the tested variations. The stiffest support and a flange **0.2 mm thinner** than nominal gave the lowest margin for both. The **6.5/4 mm** pair improved both margins on the shared mesh. On the fresh mesh its preloaded margin was **0.24 MPa lower** than the previous baseline. The **7/4 mm** pair improved both on the fresh mesh, leaving **3.24 MPa** without preload and **4.58 MPa** with preload. It adds **3.79 g** across both wing roots compared with 6.5/4 mm. [Full comparison](trainer-thicker-plate-sensitivity.md)

## Where we left off

The spar check now covers all nine trainer designs, and the six that passed the takeoff checks kept the same order. The glue model puts most of the pull and sliding load near the cut end of the carbon tube. Applying that load to the aluminum left only **0.28 MPa** of margin in the tightest run. The 7/4 mm joint is a provisional candidate while the real glue, carbon tube and body mounting still need to be checked. [Latest structural checkpoint](trainer-structural-checkpoint.md)
