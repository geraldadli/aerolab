# Trainer tail ground effect and propwash

**Problem 4 remains open.** The main-wing ground-effect reference still passes. Adding the tail correction or propwash exposes a problem in the calm departure calculation. Both solver step sizes reproduced the failures shown below. [Main-wing ground effect](trainer-ground-effect.md) · [Installation run results](trainer-installation-verification.json)

## What changed in the model

- **Tail effects.** The wing pushes air down at the horizontal tail. The model calculates that reduced tail incidence in free air, then accounts for how the ground changes the wing's wake and the tail's own lift. It adds those two changes separately because the original AeroSandbox build-up calculates the surfaces independently. [Tail downwash reference](https://ntrs.nasa.gov/citations/19930087640)
- **Propwash.** The model adds the faster air from the propeller to the parts of the main wing, horizontal tail and fin inside the calculated wake. The ideal wake speeds up and contracts behind the propeller. The model uses the existing thrust and torque calculation and estimates the change in force at each affected surface. Swirl, mixing, and how the runway changes the propeller wake need their own data. [NASA propeller slipstream model](https://ntrs.nasa.gov/citations/19760004918)

## Calm takeoff comparison

The 2.15 m trainer kept the same 11 m/s rotation trigger, controller, level runway and wheel rolling coefficient of 0.035.

| Additional physics | Run outcome at both step sizes |
| --- | --- |
| Main-wing ground effect reference | Passed, with **156.86 m** to whole-aircraft 15 m clearance |
| Tail correction | Lifted off, then left the supported airflow range before the takeoff controller handed over to sustained climb |
| Propwash, 450 W | All wheels separated before the controller commanded rotation |
| Tail correction and propwash, 450 W | All wheels separated before the controller commanded rotation |
| Tail correction and propwash, 350 W | All wheels separated before the controller commanded rotation |

At the rejected separation sample, the propwash-only and combined 450 W runs reached **9.36 m/s** and **8.93 m/s**. The net upward forces after subtracting weight were **1.35 N** and **1.57 N**. With the combined model capped at 350 W, separation occurred at **9.11 m/s** with **1.15 N** of net upward force. The three runs stopped at separation, before testing sustained liftoff. The tail-only run reached about **33° pitch** before it stopped. Its **8.54 s** last accepted sample was still in the takeoff controller's airborne phase. All **237 regression tests** passed. The takeoff acceptance check still fails with the added effects.

## What the published tests show

| Check | What the measured data showed |
| --- | --- |
| **Tail downwash near the ground** | NACA measured the air behind a plain rectangular wing one chord above a ground board. Matching the test geometry and measured wing lift, AeroLab predicted five plotted downwash angles with **0.21° RMS error**. The largest difference was **0.44°**, at the point nearest the wing wake. The report gives about **0.25°** typical measurement accuracy and says errors can be larger within the wake. [NACA TN 845, figure 5](https://ntrs.nasa.gov/api/citations/19930087640/downloads/19930087640.pdf#page=20) |
| **Propeller wake speed** | Half a propeller diameter behind an isolated 9-inch propeller, the measured centerline airspeed was **0.73×** the incoming speed. AeroLab predicted **1.20×** with the measured thrust as input. Near the outside of the wake, the test reached **1.31×** at a point where AeroLab predicted **1.14×**. The model puts too much of the acceleration near the center in this test, even when given the measured thrust. [Deters, Ananda and Selig, figure 27(a) and table 1](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf) |
| **Propeller wake at rest** | In a static test of an APC 4.2-inch propeller, the near wake was about **4.9 m/s** at the center and **8.5 m/s** partway out. AeroLab predicted **6.2 m/s** at both points. Three diameters downstream, air still moved at **1.7 m/s** just beyond the original blade radius, where AeroLab predicted zero. [Deters, Ananda and Selig, figures 16 and 17(a)](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=13) |

I read five tail points and eleven propeller points from the published plots. Estimated readout precision is about 1% of the wing half-span for probe height, 0.02 for normalized wake speed and 0.3 m/s in the static wake. The tail test checks the airflow at probe locations. Tail force and elevator response on the trainer still need independent evidence. [Benchmark inputs and results](trainer-installation-published-benchmark.json)

The University of Illinois measured **14 static operating points** for a specific APC 12 × 6 propeller. At the same measured shaft power, the trainer's fixed-efficiency disk model had **8.5% mean absolute thrust error** and **23.3% maximum error**. The reference runs covered roughly **1,047–7,547 RPM**, below the model's assumed 10,000 RPM at rated power. These data give a measured check on an isolated propeller. The actual installation and tail airflow require measurements from a matching trainer or test rig. [Static benchmark results](trainer-static-propeller-benchmark.json) · [UIUC static measurements](https://m-selig.ae.illinois.edu/props/volume-4/data/apce_12x6_static_0629od.txt)

## Why the wheels came off early in the simulation

The nose wheel separated **0.23–0.33 s** before the last main wheel. The aircraft was still accelerating, with a neutral elevator. At the rejected samples, we held the aircraft pose, speed, controls and thrust fixed and recalculated the loads with propwash turned off. Both contact step sizes gave the same result. [Wheel loads and timing](trainer-wheel-separation-diagnosis.json)

| Takeoff case | Airspeed at rejection | Added force from propwash | Net upward force with propwash | Net force with propwash off |
| --- | ---: | ---: | ---: | ---: |
| Propwash only, 450 W | 9.36 m/s | +6.08 N | +1.35 N | −4.73 N |
| Tail and propwash, 450 W | 8.93 m/s | +6.35 N | +1.57 N | −4.78 N |
| Tail and propwash, 350 W | 9.11 m/s | +5.32 N | +1.15 N | −4.17 N |

The signed forces include the trainer's weight of **22.37 N**. The direct upward component of thrust was only **0.27–0.44 N**. The aerodynamic force added by the wake is what pushed the calculation over the weight threshold. A roughly **22–25%** reduction in that added force would bring the upward force back to weight at these saved states. That is a sensitivity check on the force balance at one point in each run. Changing the force along the whole roll would also change the trajectory.

## Hardware limitation

**The team has no trainer hardware.** The first benchmarks used a different wing and two isolated propellers. Those wake tests used advance ratios of **0** and **0.58**, where advance ratio relates forward speed to propeller RPM and diameter. The trainer's rejected samples were at **0.18–0.20**. The airflow reaching this trainer's wing and tail, and the speed at which its wheels would actually leave the runway, remain unverified. Problem 4 stays open. The **11 m/s** rotation trigger and existing takeoff checks were used as-is in this study.

## Low-speed wake refinement

The follow-up used a measured ENAC wake map for a powered wing at **4.2 m/s**, **8,000 RPM**, and an advance ratio of **0.248**. The wind speed was lower than the trainer's ground-roll speed. The ratio of forward speed to propeller speed and size was closer because the test used a smaller propeller. The survey was at **1.7 propeller diameters** behind the disk, close to the trainer's wing at **1.39–1.47 diameters**. These conditions come from figure 5(a), whose printed speed and RPM give the reported advance ratio. The corresponding row in table 1 is inconsistent with those conditions. [ENAC wind-tunnel measurements, figure 5(a)](https://www.eucass.eu/component/docindexer/?id=5976&task=download#page=4)

The offline solver replaces the nearly uniform wake core with a slower center, a ring of faster air and a wider taper. The profile averages the published map around the propeller axis. It scales the new shape to match the previous wake's integrated axial momentum at full blend and keeps the previous thrust and motor model. The measured shape is blended in from the disk to the survey plane and held beyond it. Above the slow-speed range the model transitions back to the original profile.

At three radii held out from the same map, the error in the normalized velocity increase dropped from **0.156 to 0.023 RMS**. This checks the shape between sampled radii. The map also shows a strong difference between the two sides of the wake, which the averaged profile does not capture. Transfer to the trainer's tail, over **4 diameters** behind the disk, extends past the measured plane. Ground interaction, swirl, absolute wake strength and installation-specific forces remain unverified. The team has no trainer hardware for a matching test. [Profile and six reruns](trainer-low-advance-wake-verification.json)

| Case | Previous rejection speed | Refined rejection speed at both step sizes | Net upward force at the refined rejection |
| --- | ---: | ---: | ---: |
| Propwash only, 450 W | 9.36 m/s | 9.29 m/s | +1.06 N |
| Tail and propwash, 450 W | 8.93 m/s | 8.93 m/s | +1.63 N |
| Tail and propwash, 350 W | 9.11 m/s | 9.11 m/s | +1.30 N |

In every refined run the wheels separated before the **11 m/s** trigger, with the elevator neutral. Halving the contact step from **0.50 ms** to **0.25 ms** reproduced the rejection speeds to within **0.000001 m/s**. The post-liftoff solver steps were **2.50 ms** and **1.25 ms**. The runs ended before they reached that phase, so there is no 15 m clearance result to compare against the **0.05 m** limit. At the same saved states from the original runs, the refined wake added **0.08–0.11 N** more upward force. The radial redistribution alone did not fix the early separation.

## Ground-roll propwash strength

**Thrust.** At the same measured shaft power and wind speed, AeroLab predicted **16% less thrust on average** over nine APC Thin Electric 12 × 6 measurements near the trainer's advance ratio. These UIUC tests ran at **3,040–5,993 RPM**. The separate Dayton test of the same propeller type reached **7,802 RPM**, **10.13 m/s**, and **270 W** at the shaft. It measured **14.75 N** versus AeroLab's **12.68 N**. With Dayton's tunnel blockage correction, the model gives **12.95 N** at **9.62 m/s**. The Dayton tunnel-flow reading is distinct from local downstream wake speed. [UIUC propeller data](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html) · [Corrigan, table 15](https://core.ac.uk/download/pdf/232840905.pdf)

**Wake speed.** In ENAC's powered-wing test at **10.1 m/s**, the measured wake averaged about **11.1 m/s** at the center and reached **14.5 m/s** across the sampled radii. The closest advance-ratio test used **4.2 m/s** incoming flow and reached **11.8 m/s**. These are plot readouts for a smaller, three-blade propeller. The report supplies no paired measured thrust for those wake maps. The fitted equivalent thrust in the evidence file is inferred from the map. In the independent Deters test at **10.97 m/s**, AeroLab used the measured **1.62 N** of thrust and still predicted **13.22 m/s** at the center, versus about **8.01 m/s** measured. At **0.9 propeller radius**, it predicted **12.53 m/s** versus **14.37 m/s** measured. The errors reverse across the wake, so one strength multiplier cannot match that profile. [ENAC figure 5](https://www.eucass.eu/component/docindexer/?id=5976&task=download#page=4) · [Deters et al., figure 27 and table 1](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf)

**Trainer sensitivity.** At the original rejected states, I held the aircraft position, attitude and speed fixed and lowered the modeled electrical power until its upward force equaled its weight. That required a **25–27% drop in modeled thrust**. This is a force-balance sensitivity check at saved states. The two measured APC datasets give no support for a reduction of that size. An RPM scaling exercise also exposed a mismatch in the input assumptions. At the 450 W setting, the model uses **10,000 RPM** and **383 W** at the shaft, while scaling the measured 5,993 RPM propeller curve to the same speed and RPM implies about **579 W**. That scaling extends beyond measured RPM and is recorded as a sensitivity exercise. [Benchmark and saved-state results](trainer-propwash-strength-benchmark.json)

**Limitation.** The team has no trainer hardware. The published tests do not pair shaft power, RPM, thrust and local wake speed on the installed trainer at **8.9–9.4 m/s**. The **11 m/s** trigger is still the reference, and Problem 4 remains open.

## Wing and runway redirection during ground roll

**Wing.** The ENAC wind-tunnel test measured the two halves of the wake shifting sideways in opposite directions after passing the wing. At the closest tested advance ratio, **0.25**, each half shifted about **0.18 propeller radii** by the survey plane. The offline model applied that shift gradually from the trainer wing's leading edge. At the trainer's propeller size that is up to **27 mm** downstream, with the modeled shift bounded by **4.3 mm** at the wing force-sampling stations. The model uses the nearest measured shift for the trainer's lower advance ratios. [ENAC figure 13](https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=14)

**Runway.** The mathematical reflection redirects the portion of the wake that would extend below a flat runway. A boundary check confirmed zero flow into the runway, and the axial momentum calculation preserves the total for a parallel wake. At the original rejection states, the blade tips cleared the runway by **31–37 mm**, and the reflected flow fell outside the wing and tail sampling stations. The measured Delft ground vortices involved an isolated eight-blade propeller at **2.7 m/s** with much higher thrust relative to freestream speed. Those measurements show effects that the flat boundary approximation leaves open. [Delft ground-vortex measurements](https://link.springer.com/article/10.1007/s12650-017-0439-1)

| Case | Refined wake reference | Runway only | Wing only or both |
| --- | ---: | ---: | ---: |
| Propwash only, 450 W | 9.291 m/s | 9.291 m/s | 9.292 m/s |
| Tail and propwash, 450 W | 8.933 m/s | 8.933 m/s | 8.935 m/s |
| Tail and propwash, 350 W | 9.112 m/s | 9.112 m/s | 9.114 m/s |

Speeds are solver samples at the rejected wheel-separation check. All **18 new runs** rejected separation before the **11 m/s** trigger. Each case and model combination agreed at **0.50 ms** and **0.25 ms** contact steps. The runs ended before the airborne integration and the 15 m clearance check. Comparing each model at the same original aircraft states, the wing shift added about **0.0023 N** of upward force. The runway reflection yielded **0 N** of change there. The modeled effects are too small to explain or eliminate the early separation. [All 18 reruns](trainer-wake-redirection-verification.json)

**Hardware limitation.** The team has no trainer hardware. This test covers a lateral shift of the wake across the wing and reflection from an ideal flat surface. The actual upstream flow around the wing, swirl-induced changes in wing lift, runway boundary-layer flow, ground vortices and changes to propeller loading remain unverified. Problem 4 stays open.

## Propeller swirl across the wing

The propeller spins the air behind it. With the trainer's assumed spin direction, the inner **left wing sees a steeper incoming flow and gains lift**, while the inner **right wing sees a shallower flow and loses lift**. The offline model adds the mean rotation of the wake to the existing axial airflow at the wing strips. It limits the swirl using the modeled shaft torque and the power available after axial acceleration. The existing wing and runway wake redirection stay active. [Experiments with a centered propeller](https://portfolio.erau.edu/files/39868925/Experiments%20of%20Propeller-Induced%20Flow%20Effects%20on%20a%20Low-Reynolds-N.pdf)

The old local lift relation was fitted from **−5° to +7°**. Swirl sent the combined 450 W case beyond that range during ground roll, reaching about **−12° to +16°** at the sample near **3 m/s**. The reruns use an AeroSandbox/NeuralFoil NACA 2412 section table for the change attributable to swirl. At the original rejected aircraft states, the old relation predicted only **0.10–0.12 N** of total lift reduction at full swirl. The section table gave **1.20–1.31 N**. The two methods agree on which side gains lift. The difference in total lift depends on how the airfoil responds to angle.

In a published static bench test of a 5-inch propeller, two swirl-speed readings were about **1.43–1.49 m/s**. Feeding that rotor's measured thrust and torque coefficients into AeroLab gave **2.65–2.78 m/s** at those radii. I therefore ran a second trainer sensitivity case with **54%** of the modeled torque carried as swirl. This transfer factor comes from a different rotor and flow condition. [Deters et al., figure 31(b)](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=23) · [UIUC static coefficients](https://m-selig.ae.illinois.edu/props/volume-2/data/da4002_5x3.75_static_1121md.txt)

At the same original state for the combined **450 W** case, the reduced-swirl model added **2.07 N** on the left and removed **2.58 N** on the right, for a net reduction of **0.51 N**. It produced a **+0.34 N·m** rolling moment on the wing, opposing the model's **−0.37 N·m** propeller reaction. The plot shows the change per metre of span near the roots. [Full-strength results](trainer-wing-swirl-verification.json) · [Reduced-strength results](trainer-wing-swirl-reduced-strength.json)

![Change in upward force across the wing roots at 8.93 m/s](trainer-wing-swirl-span.png)

| Case | Before swirl | Reduced swirl | Full modeled swirl |
| --- | ---: | ---: | ---: |
| Propwash only, 450 W | 9.29 m/s | 9.55 m/s | 9.86 m/s |
| Tail and propwash, 450 W | 8.93 m/s | 9.12 m/s | 9.43 m/s |
| Tail and propwash, 350 W | 9.11 m/s | 9.29 m/s | 9.63 m/s |

All **12 new runs** still rejected early wheel separation. Both contact step sizes, **0.50 ms** and **0.25 ms**, agreed at each strength. The **11 m/s** trigger stayed in place. The aircraft reached neither commanded rotation nor the airborne clearance phase in these runs.

**Hardware limitation.** The team has no trainer hardware. These runs check mean swirl on the main wing. Actual blade-passage effects, turbulent flow at the wing, and swirl at the tail and near the runway remain unverified. Problem 4 stays open.

## Propeller swirl at the tail

The horizontal tail can push the nose up by pushing down behind the balance point. The vertical fin sees the same spinning wake from the side, which can turn the nose sideways. This offline model adds the two effects separately to the wing-swirl model. It uses NACA 0012 section calculations from AeroSandbox and NeuralFoil, and reuses the 54% and 100% modeled swirl strengths from the wing study. The published wake measurements reach three propeller diameters behind the propeller. The trainer’s tail sits about 4.3–4.7 diameters back, so the tail velocities are extrapolated. [Published wake measurements](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf)

### Pitch

At the same earlier separation states, with the aircraft and controls held fixed, the horizontal tail added **0.24–0.41 N·m** nose-up. The fin’s pitch contribution was under **0.02 N·m** and its sideways turning moment was **1.38–2.65 N·m**. Together, the tail changes reduced net upward force by **0.29–0.49 N** at those states. A nose-up push therefore occurred alongside less upward force on the aircraft.

### Early liftoff

With swirl enabled on both tail surfaces, all three cases left the model’s supported sideways-flow or yaw-rate range around **8 m/s** at both step sizes and both swirl strengths. The controller requested more control deflection than allowed in every run, and each run stopped before rotation.

Turning off the fin’s swirl increment for a diagnostic replay let the cases reach early separation. Each entry shows the airspeed at the first controller sample with all three wheels clear. The contact steps of **0.50 ms** and **0.25 ms** agree to the displayed precision. Every case includes main-wing ground effect.

| Case | 54% wing only | 54% wing + horizontal tail | 100% wing only | 100% wing + horizontal tail |
| --- | ---: | ---: | ---: | ---: |
| Propwash only, 450 W | 9.551 m/s | 9.322 m/s | 9.860 m/s | 9.524 m/s |
| Tail ground effect and propwash, 450 W | 9.123 m/s | 8.963 m/s | 9.426 m/s | 9.233 m/s |
| Tail ground effect and propwash, 350 W | 9.291 m/s | 9.119 m/s | 9.630 m/s | 9.386 m/s |

In the diagnostic, the horizontal tail made wheel separation occur **0.16–0.34 m/s earlier** than with wing swirl alone. The aircraft was **0.31–0.55°** more nose-up at the respective separation samples. The **11 m/s** trigger and **0.05 m** clearance comparison limit remain in place. All runs ended before the 15 m clearance check.

**Hardware limitation.** The team has no trainer hardware. The published tests do not measure this installed tail near a runway. Wing shielding, decay and spreading of the rotating wake, and ground interaction with the swirl itself remain unverified. Problem 4 stays open. [Tail swirl replay data](trainer-tail-swirl-verification.json)

### How much swirl reaches the fin

At **7.03 m/s** in the 450 W configuration, the model put **49% of the fin area** inside the swirling wake, **4.50–4.67 propeller diameters** behind the disk. The table compares both swirl strengths at the same aircraft state and control settings. The sideways speeds are magnitudes of the air's motion relative to the fin. Both settings turn the nose left.

| Swirl setting | Mean sideways speed over the exposed fin | Peak sideways speed | Fin side force | Left yaw moment |
| --- | ---: | ---: | ---: | ---: |
| Reduced | 1.25 m/s | 1.86 m/s | 1.67 N | 1.50 N·m |
| Full modeled | 2.32 m/s | 3.45 m/s | 2.94 N | 2.64 N·m |

The fin is roughly **0.90 m behind the balance point**, so the sideways force gets a long lever. The propeller also raises the average front-to-back airflow on the exposed fin from about **7 to 18 m/s**. In a fixed-state check, keeping the same swirl and removing only that speed increase cut the modeled yaw from **1.50 to 0.51 N·m** at reduced swirl and from **2.64 to 0.66 N·m** at full swirl. Halving the sideways airflow alone gave **0.75** and **1.39 N·m**, respectively. These are force comparisons at one instant. The audit also reads the archived 3, 5, and 7 m/s samples for all three scenarios at both contact step sizes. [Fin swirl audit data](trainer-fin-swirl-audit.json)

The model keeps the swirl confined to the same compact radial profile and carries the selected share of shaft torque back to the tail with no separate distance-decay term. At this sample the power cap is inactive. Published propeller-only measurements found swirl persisting to **3 diameters** in advancing flow and spreading and weakening in static air. At a closer operating speed, a separate wing experiment found the wing shifted the wake sideways, with measurements only **1.7 diameters** aft. These tests support allowing both persistence and redistribution, with no direct measurement for the installed trainer fin. Problem 4 stays open and the rotation trigger remains **11 m/s**. [Deters et al., figures 15 and 22](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf) · [Leng et al., powered-wing measurements](https://www.eucass.eu/doi/EUCASS2019-0147.pdf)

### How the wake weakens and spreads before the fin

The GWS 5 × 4.3 measurements give two ways the rotating wake can develop. Between **2 and 3 propeller diameters** behind the disk, the advancing-flow peak drops from about **2.5 to 2.3 ft/s** with little change in width. In static air, the peak falls from about **5.3 to 4.1 ft/s**, and the outer radius where the swirl is a quarter of its peak grows from about **1.09 to 1.14 propeller radii**. These are approximate values read from the figures. [Advancing flow, figure 22(b)](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=16) · [Static air, figure 15(b)](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=11)

We applied the measured per-diameter changes from 2 diameters out to the trainer fin’s representative station at **4.58 diameters**. The comparison held the propeller thrust, forward wake speed, wing and horizontal-tail models fixed. The table shows the magnitude of the fin’s left turn at the same **7.03 m/s** aircraft state for the 450 W combined case.

| Fin wake model | Peak swirl retained | Wake radius | Reduced-swirl yaw | Full-swirl yaw |
| --- | ---: | ---: | ---: | ---: |
| Previous compact wake | 100% | 100% | 1.50 N·m | 2.64 N·m |
| Advancing-flow trend | 81% | 100% | 1.20 N·m | 2.20 N·m |
| Static-air trend | 52% | 112% | 0.82 N·m | 1.52 N·m |

The wider wake covered **57% of the fin**, up from **49%**. With the same reduction in peak speed and the original radius, the moments were **0.77 and 1.44 N·m**. Spreading restored a little of the turning force by reaching more fin area. It still left the static-air model well below the original compact wake.

All **24 replays** stopped at **7.93–7.99 m/s** when they exceeded the supported sideways-flow or yaw-rate range. That covers the three cases, both torque settings, both wake trends, and both contact step sizes. Both step sizes gave the same outcome in every comparison and differed in terminal airspeed by less than **0.000001 m/s**. The runs ended before all wheels were confirmed clear, before the **11 m/s** trigger, and before the 15 m clearance check. The **0.05 m** clearance comparison limit remains in place. [Full transport replay data](trainer-fin-swirl-transport-verification.json)

**Hardware limitation.** The measured traces are from an isolated five-inch propeller. The trainer uses a twelve-inch propeller and passes the wake around the wing and fuselage near a runway. The **2-to-3 diameter** trends provide test settings and the extension to **4.58 diameters** is an extrapolation. Installed swirl at the trainer fin remains unmeasured. Problem 4 stays open.

### Why the rudder and nose wheel cannot recover before 8 m/s

The ground-roll controller holds the rudder at zero below **7 m/s**. By the first sample above that speed, the reduced-swirl runs using the stronger static-air decay were already turning left at **12.8–13.3°/s**. At the next controller sample the rudder had reached **0.6°**, consistent with its **60°/s** rate limit and **10 ms** controller interval. The rate limit applies even when the controller wants more deflection immediately.

These are the modeled turning moments in the 450 W combined case with static-air decay. The fin column is its swirl-induced contribution with the rudder centered. The right-turning rudder contribution is the change from center to the achieved deflection at the same aircraft state. The nose wheel is fixed, so its sideways grip reacts to slip. The last column gives the maximum sideways moment allowed by the tire model at the computed wheel load, regardless of actual slip direction.

| Airspeed | Fin, left | Rudder, right | Nose wheel, right | Nose wheel sideways limit |
| --- | ---: | ---: | ---: | ---: |
| 5.01 m/s | 0.74 N·m | 0 | 0.21 N·m | 0.24 N·m |
| 7.01 m/s | 0.81 N·m | 0 | 0.04 N·m | 0.04 N·m |
| 7.98 m/s | 0.85 N·m | 0.89 N·m | 0 | 0 |

Near the stop the rudder was already slowing the turn. It had reached **3.28°** and could produce up to **1.07 N·m** of right yaw at the full **4°** deflection at that same state. Both main wheels were still loaded and together added **0.19 N·m** of right yaw in the 450 W combined case. The nose wheel carried zero load before the stop in all cases. At the first attempted step above 8 m/s, the weaker static-air runs were still turning at **4.95–6.45°/s**, beyond the table’s **4.26°/s** equivalent yaw-rate limit for the 2.15 m span. Those runs had no rudder saturation. In the advancing-flow trend, the rudder reached **4°** and still could not cancel the neutral-rudder fin contribution by itself. The yaw-rate limit was exceeded there as well.

All **12 replays** reproduced the archived stops across the three departure cases, both reduced-swirl transport trends, and both contact step sizes. The **11 m/s** rotation trigger remains in place. This offline audit measures what the current model gives the rudder and fixed nose wheel. Trainer tire grip, rudder authority and installed swirl are still unmeasured, so Problem 4 stays open. [Yaw authority replay data](trainer-ground-yaw-authority.json)

### Starting the rudder earlier

The offline test let the rudder respond to yaw at **6, 5, or 3 m/s** during acceleration. Below **7 m/s**, the controller used the rudder alone for that correction. At **7 m/s**, the original joint rudder and aileron controller took over. The rudder retained its **±4°** travel limit and **60°/s** rate limit. The pitch controller still starts rotation at **11 m/s**.

Each setting covers the three departure cases, both reduced-swirl wake trends and both contact step sizes. The wheel separation speeds are from the first controller sample at which all three wheels were clear. The **7 m/s** row comes from the yaw authority audit. The staged controller reproduced both 450 W combined baseline runs.

| Rudder starts at | Stopped by yaw near 8 m/s | All wheels clear before commanded rotation | Airspeed at early separation |
| --- | ---: | ---: | ---: |
| 7 m/s | 12 | 0 | — |
| 6 m/s | 6 | 6 | 9.09–9.24 m/s |
| 5 m/s | 4 | 8 | 8.92–9.34 m/s |
| 3 m/s | 0 | 12 | 8.96–9.32 m/s |

Starting at **3 m/s** let all twelve runs get past the **8 m/s** yaw check. The trainer still pointed **3.2–9.0° left** at wheel separation. All twelve separated before commanded rotation, so none reached the 15 m obstacle clearance check. Both step sizes gave the same outcome in every comparison. The results show how controller timing affects the modeled ground roll. Installed swirl, tire grip, rudder authority and early wheel separation still lack trainer measurements. Problem 4 stays open. [Earlier rudder replay data](trainer-early-rudder-verification.json)

### Why the wheels still leave early with the rudder at 3 m/s

The **12 offline replays** cover all three cases, both reduced-swirl wake trends and contact steps of **0.50 ms** and **0.25 ms**. They reproduce the earlier stops with the elevator centered and the **11 m/s** rotation trigger in place. The table uses the first contact substep that brackets the last wheel leaving the surface. The controller observes the same event at the following 10 ms sample, which accounts for the slightly higher speeds in the previous table.

| Case | Last wheel clears | Nose-up pitch | Upward force above weight |
| --- | ---: | ---: | ---: |
| Propwash only, 450 W | 9.271–9.273 m/s | 1.08–1.10° | 1.21–1.29 N |
| Propwash + tail ground effect, 450 W | 8.916–9.169 m/s | 1.61–1.63° | 1.12–1.38 N |
| Propwash + tail ground effect, 350 W | 9.096–9.120 m/s | 1.61–1.64° | 1.22–1.24 N |

#### Lift

The trainer weighs **22.37 N**. When the last wheel cleared, the air pushed up with **22.99–23.33 N**, with another **0.32–0.50 N** from the upward component of thrust. The largest added lift term was the faster air blowing straight back from the propeller, which added **5.57–6.61 N**. Main-wing ground effect added **0.85–1.12 N**. At the same aircraft states, removing the propeller wake increments while retaining thrust and ground effect left the aircraft **3.52–4.62 N short of weight support**.

#### Pitch

The airframe was still pitching nose-up at **7.0–11.0°/s** as the mains cleared, with zero elevator command. The horizontal tail's swirl increment added **0.26–0.29 N·m** nose-up at those samples. In a frozen-state sensitivity check, levelling the aircraft while keeping its velocity and controls fixed removed **4.17–5.82 N** of upward aerodynamic force. The modest nose rise made a substantial difference to the wing loading.

#### Wheel loads

The nose wheel's final loss of load came first at **6.73–7.46 m/s**. At the first sample above **8 m/s**, the nose was unloaded and the two main wheels still carried **5.12–6.44 N** together. The last main wheel lost its load at **8.75–9.12 m/s**. Its gap opened after that, with the aircraft already moving upward at **0.026–0.030 m/s**. Both step sizes agreed on the last wheel or tied pair in each case. The force and movement at separation establish a modeled departure from the runway. The controller ends the run before sustained climb can be evaluated. Trainer propwash, pitch and wheel loads remain unmeasured, so **Problem 4 stays open**. [Wheel separation force and contact data](trainer-early-rudder-wheel-separation.json)

### Testing a small nose-down elevator command

The offline controller applied a fixed nose-down elevator request from **3 m/s** during ground roll. The rudder still came in at **3 m/s** and the aileron at **7 m/s**. The normal rotation controller resumed at **11 m/s**, with the same elevator travel and **45°/s** rate limit. Each setting covers all three cases, both reduced-swirl wake models and both contact step sizes.

| Nose-down elevator | Early all-wheel separation | Reached commanded rotation | All wheels clear after rotation |
| --- | ---: | ---: | ---: |
| 0° baseline | 12 | 0 | 0 |
| 0.5° | 12 | 0 | 0 |
| 1.0° | 12 | 0 | 0 |
| 2.0° | 4 | 8 | 8 |
| 2.5° | 0 | 12 | 6 |

**1° came closest to level.** From **8 m/s** to separation, pitch stayed **0.01–0.38° nose-up**. The wheels still cleared at **9.89–10.16 m/s**, with air and thrust together exceeding weight by **0.55–1.10 N**. The 450 W combined case still separated at **10.78–10.82 m/s** with the 2° setting.

**2.5° reached the trigger in every case.** Pitch was **0.75–1.10° nose-down** at the handoff. Both main wheels were already clear by **4.4–8.4 mm**, leaving **0.83–1.53 N** of support at the nose wheel. Six runs reached all-wheel separation after rotation and later stopped when the sideways airflow exceeded the model’s limit. The other six stopped on the yaw-rate limit during rotation. The 2° runs that separated after rotation also stopped on the sideways-flow limit. Two 2° advancing-wake case variants also failed the site geometry check. Neither setting reached the 15 m clearance check. Both step sizes agreed on the outcome categories. Problem 4 stays open. [0.5°, 1°, and 2° replay data](trainer-ground-elevator-verification.json) · [2.5° replay data](trainer-ground-elevator-2p5-verification.json)

### Elevator feedback from pitch and wheel loads

The offline controller began adjusting the elevator at **3 m/s**, alongside the rudder. It used pitch and pitch rate to aim for level. The wheel-load version tipped the target slightly toward an unloading wheel, using the lighter main wheel when checking the rear pair. The load feedback aimed for **0.25 N** per wheel, with a target-pitch adjustment of up to **0.5°** either way. Ground-roll elevator requests stayed within **±2.5°** and retained the **45°/s** actuator rate limit. The rotation trigger stayed at **11 m/s**.

| Feedback | Pitch from 8 m/s to separation | First loss of nose-wheel load | All wheels clear | Reached 11 m/s |
| --- | ---: | ---: | ---: | ---: |
| Pitch and pitch rate | 0.06–0.14° nose-up | 8.51–9.18 m/s | 9.96–10.27 m/s | 0/12 |
| Pitch, pitch rate and wheel loads | 0.03–0.12° nose-up | 8.59–9.28 m/s | 10.03–10.32 m/s | 0/12 |

The main wheels with load feedback first unloaded between **9.82 and 10.16 m/s**. By the all-wheel-clear sample, air and thrust exceeded weight by **0.45–0.62 N** even though the trainer stayed close to level. With both feedback laws, all three cases and both wake trends gave the same outcome at **0.50 ms** and **0.25 ms**. The speed differences between steps were under **0.000012 m/s**. [Feedback replay data](trainer-ground-pitch-load-verification.json)

At **11 m/s** and full ground-roll throttle, a separate force check sampled pitch within **±0.5°**, elevator within **±2.5°**, and wheel compression from first contact to an additional **6 mm**. These were fixed, straight, wings-level states. Wherever the upward forces could balance weight with all three wheels loaded, the model still produced **2.32–5.45 N·m** of nose-up torque. Every sampled vertical balance therefore still drove the nose up. This result applies to the tested trainer model and settings. Problem 4 stays open. [Force-balance data](trainer-ground-support-at-rotation.json)

### Reducing throttle late in the ground roll

The offline test kept the same pitch and wheel-load feedback, started the rudder at **3 m/s**, and used the existing throttle rate limit of **0.60 per second**. Each trial reduced the motor request at a chosen airspeed to a fraction of that case’s configured power limit. For the 350 W case, the full-power request matched the motor’s 350 W ceiling so there was no extra throttle travel above the ceiling to unwind. The original rotation controller took over at **11 m/s**. The simulator checked wheel loads between controller updates and logged the final wheel clearance separately from the next **10 ms** controller sample.

| Begin reduction | Target power | Rotation commanded | All three wheels loaded until the command |
| --- | ---: | ---: | ---: |
| 8 m/s | 75% | 0/12 | 0/12 |
| 8 m/s | 45% | 0/12 | 0/12 |
| 7 m/s | 45% | 0/12 | 0/12 |
| 6.5 m/s | 35% | 4/12 | 0/12 |
| 6 m/s | 30% | 12/12 | 4/12 |

At **8 m/s**, both targets gave the same result in the 450 W cases. The throttle was still ramping down when the wheels cleared, with actual power above even the 75% target. Starting at **7 m/s** delayed the all-wheel-clear controller sample to **10.73–10.95 m/s**. With the 35% target, the propwash-only runs briefly crossed 11 m/s as the last wheel cleared, before the controller issued a rotation command. [Initial throttle reductions](trainer-late-throttle-verification.json) · [Earlier throttle reductions](trainer-late-throttle-earlier-verification.json)

The strongest cut reached the trigger in every replay. The **350 W combined case** reached it on all three wheels at **105 W**, with the lightest wheel carrying **0.003–0.039 N** at the handoff and pitch within **0.01°** of level. In both 450 W cases, at least one wheel had unloaded by **10.90–10.94 m/s**. Every trial that received a rotation command later hit a modeled yaw-rate or sideslip limit before establishing rotation. Both contact step sizes agreed on the outcome categories for all three cases and both wake trends. The tests ended at or before rotation and leave sustained takeoff, trainer measurements, and **Problem 4** open.

### The 350 W throttle and rudder handoff

The 350 W case entered the rotation command at **105 W** with the 30% schedule and at **122.5 W** with the 35% schedule. Rotation requested **202.5 W** from the 450 W-rated model. The power rose by at most **270 W/s** under the existing throttle rate limit. All wheels cleared **0.03–0.08 s** after the command in the original replays. The airborne request then changed to **180 W**, which the motor reached **0.22–0.28 s** after the rotation command. The actual motor power never reached 202.5 W. The solver entered its airborne phase with the formal rotation checkpoint still unset.

#### Throttle transition

The held-power replay kept the entry power throughout rotation and the subsequent airborne observation. The pitch, rudder and wheel model settings were the same. Times in the table are measured from the **11 m/s** command to the rejected aerodynamic substep.

| Wake and late-power setup | Original power handoff | Entry power held |
| --- | --- | --- |
| Advancing-flow, 35% from 6.5 m/s | Yaw-rate limit at 0.38 s | Within both limits through 0.42–0.43 s |
| Advancing-flow, 30% from 6 m/s | Sideslip limit at 0.48 s | Sideslip limit at 0.49 s |
| Static-air, 35% from 6.5 m/s | Sideslip limit at 2.94 s | Sideslip limit at 2.39 s |
| Static-air, 30% from 6 m/s | Sideslip limit at 4.20–4.21 s | Sideslip limit at 2.92 s |

Holding power avoided the immediate yaw-rate exceedance in the first row over its matched observation window. It reduced the rightward yaw rate at the advancing-flow 30% stop from **6.39 to 5.54°/s**, while sideslip still reached **−3°**. In the static-air replays, holding power brought the sideslip limit forward. Evaluating the two powers at the same original aircraft state and control angles added up to **0.07 N·m to the left** from aerodynamic loads. Changing throttle affects how the transition develops, while a direct right-turning kick from the power rise is absent from this comparison.

#### Rudder response

Right rudder reached **3.29°** at most, inside the **±4°** limit, and matched each recorded controller command. In the advancing-flow 35% replay, it produced **1.46 N·m** of right yaw just before rejection. The fin and the rest of the airflow together opposed it by about **1.40 N·m**, and all wheel reactions were zero. The remaining right yaw moment drove an already established turn into the limit.

The controller steers toward runway heading using heading and yaw rate. Sideslip can still grow when the nose turns right and the aircraft’s path stays left. In the static-air 30% replay, the nose pointed about **1.92° right** and the horizontal path still pointed **1.47° left** at the last valid sample. The local sideways airflow then crossed **−3°** while the yaw rate was only about **1.25°/s**. That distinction explains why the static-air runs reached the sideslip limit even with modest yaw rates.

The **0.50 ms** and **0.25 ms** contact steps agreed on every limit type, with rejected-event timing within **5 ms**. These are offline checks of modeled controls and aerodynamics. The trigger remains **11 m/s** and **Problem 4 stays open**. [Throttle, rudder and yaw replay data](trainer-rotation-throttle-rudder-audit.json)

### Sideslip feedback during rotation

The offline controller adds a yaw correction when the air-relative flight path lies to either side of the nose. It starts at the **11 m/s** rotation command and continues through the initial airborne phase. The correction augments the existing heading and yaw-rate feedback, with a gain of **12 s⁻²** on sideslip in radians and a cap of **0.35 rad/s²** of added yaw acceleration. The throttle handoff and rudder travel and rate limits retain their previous values. All eight replays match the archived entry speed and power before feedback begins.

| Wake model | Late power | Previous stop | Peak sideslip with feedback | Five-second replays within both lateral limits |
| --- | ---: | --- | ---: | ---: |
| Advancing-flow | 35% | Yaw-rate limit at 0.38 s | 1.55° | 2/2 |
| Advancing-flow | 30% | Sideslip limit at 0.48 s | 1.46° | 2/2 |
| Static-air | 35% | Sideslip limit at 2.94 s | 0.49° | 2/2 |
| Static-air | 30% | Sideslip limit at 4.20–4.21 s | 0.44° | 2/2 |

Peak normalized yaw rate was **0.00660**, within the model’s **0.01000** limit. Peak rudder deflection was **2.53°**, within its **±4°** travel. The two contact step sizes agreed on every outcome and differed in peak sideslip by less than **0.0003°**. [Sideslip feedback replays](trainer-rotation-sideslip-feedback.json)

The formal rotation checkpoint remains unresolved. The wheels cleared **0.04–0.08 s** after the command at only **0.02–0.08° nose-up**. The checkpoint requires the nose to rise past **0.25°** with the mains still carrying load. These replays show improved lateral alignment through the five-second offline window. Problem 4 stays open.

### Pitch and elevator handoff at rotation

The offline test keeps the **11 m/s** trigger, the same motor-power transition, and sideslip feedback. At the rotation command, it captures the current pitch and elevator position. A **60 ms smooth blend** starts from those values. A full nose-up request provides a comparison within the existing **45°/s** actuator limit. The **bounded ramp** blends the pitch target from the measured pitch and requests only one reachable nose-up elevator increment per **10 ms** controller tick. It limits the nose-up request to **−2.5°**. The test ends at the formal rotation checkpoint or after **0.40 s** of observation.

| Handoff | Met the existing rotation checkpoint |
| --- | ---: |
| 60 ms blend of pitch target and elevator request | 0/8 |
| Full nose-up request, with the existing actuator rate limit | 8/8 |
| Bounded pitch and elevator ramp | 8/8 |

At the trigger, both mains together carried only **0.014–0.257 N**. With the 60 ms blend, their first joint loss of load came after **3–40 ms**, with pitch still below **0.01°**. The full nose-up comparison established rotation while the mains still carried load. It requested a roughly **13.3°** elevator change at the first tick even though the actuator could move only **0.45°** in that tick.

The bounded ramp made the first requested change **0.45°** and used successive increments of the same size. All eight tests recorded the rotation checkpoint **70 ms** after the command, at **0.296–0.328° nose-up**. The nose was **2.19–2.50 mm** clear and both mains were still loaded, carrying **1.51–1.82 N** together. Achieved elevator deflection was about **1.82–1.86° nose-up** at the checkpoint. Peak sideslip stayed within **1.12°** and normalized yaw rate within **0.00660**.

Both wake models, both late-power schedules and both contact step sizes agree on the checkpoint result. This test stops at established rotation. Sustained liftoff, climb and trainer measurements remain open under **Problem 4**. [Pitch handoff replay data](trainer-rotation-pitch-handoff.json)

### From rotation to sustained liftoff and initial climb

The 350 W calm-air continuation starts with the same **11 m/s** command, sideslip feedback and two late-roll power schedules (**105 W** and **122.5 W**). Each wake model was replayed at **0.50 and 0.25 ms** ground-contact steps, paired with **2.50 and 1.25 ms** climb steps. The unchanged elevator ramp reproduced all eight archived rotation states. Continuing to pull nose-up reached the aerodynamic model's pitch-rate limit **76–79 ms** after the command while the main wheels were still loaded.

The taper releases the elevator ramp when the scaled pitch rate first reaches **0.0015**, half the supported **0.003** limit. Pitch feedback then takes over with a capped rate target during rotation. Established rotation still occurred at **70 ms** in all eight replays. The wheels cleared **100–110 ms** after the command. The aircraft stayed airborne for about **0.52 s** without wheel recontact, reached **0.50 m** at its center of gravity, and met the positive climb-rate and **0.10 m** wheel-gap checks at **23.04–25.56 m** from the start.

| Wake model | Sustained liftoff with taper | Initial climb with taper | What stopped the departure |
| --- | ---: | ---: | --- |
| Advancing flow | 4/4 | 0/4 | The wing crossed the runway's side boundary during the roll. The climb handoff was already 2.75–2.90 m left of center and 4.55–5.01° left of runway heading. |
| Static-air | 4/4 | 0/4 | The climb controller ran for 1.60–1.66 s before the aircraft center exceeded 2 m left of center. The wing had already crossed the side boundary. At rejection the aircraft was flying at 15.12–15.20 m/s on a 6.60–6.80° upward path, both within the climb targets. |

The liftoff checkpoint tracks wheel separation and upward motion. The separate site check uses the full aircraft, so a run can meet the liftoff checkpoint and still leave the runway-side boundary. Initial climb requires three continuous seconds at **13–17 m/s** on a **4–8°** upward path, within the existing bank, heading and sideways limits. Both step sizes agreed on every outcome and final along-runway distance differed by less than **0.1 mm**. The taper is an offline test against the existing model ranges and actuator limits. Trainer measurements remain unavailable and **Problem 4 stays open**. [350 W continuation replay data](trainer-350w-initial-climb-verification.json)

### Runway centerline guidance during the ground roll

By **3 m/s**, the advancing-flow trainer was already pointing **4.31° left**. We tested two ways to steer back toward the runway centerline using the aircraft's position and sideways speed. The rudder-only trial started at **3 m/s**. The nose-wheel trial started at **0.5 m/s** and kept the original rudder controller. The modeled wheel steered up to **4°** with a **40°/s** rate limit, then moved back toward straight ahead at rotation. The tire model only produces steering force while the wheel carries load.

| Ground-roll guidance | Peak sampled drift, advancing flow | Peak sampled drift, static-air | Initial climb, advancing flow | Initial climb, static-air |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 1.94–2.15 m | 0.84–0.94 m | 0/4 | 0/4 |
| Rudder only | 1.96–2.20 m | 0.77–0.83 m | 0/4 | 4/4 |
| Steerable nose wheel | 0.62–0.70 m | 0.026 m | 4/4 | 4/4 |

Each row covers both late-roll power schedules and both step sizes in calm air. All eight nose-wheel runs established rotation, sustained liftoff and met the three-second initial-climb check. The full aircraft stayed inside the **6 m** runway-side corridor throughout those replays. The **11 m/s** rotation trigger, pitch-rate taper, sideslip feedback after rotation and existing flight limits stayed in place. This offline result uses assumed steering and tire behavior. Trainer measurements and **Problem 4** remain open. [Centerline replay data](trainer-350w-centerline-verification.json)

Both step sizes agreed on the outcome of every replay. In the two nose-wheel pairs at **105 W** late-roll power, the path angle crossed the **8°** climb gate on opposite sides of a controller tick. The recorded climb checkpoint was **10 ms** and about **0.16 m** apart, while along-runway positions differed by less than **0.05 mm** at the same time. All four advancing-flow nose-wheel runs reached the assumed **4°** steering limit.

### Full-aircraft clearance of the 15 m obstacle

The eight calm-air nose-wheel replays use the **11 m/s** rotation trigger, both late-roll power schedules and the same 0.50/0.25 ms contact steps paired with 2.50/1.25 ms airborne steps. The replay first checks when the lowest part of the aircraft rises above **15 m**. That part was the right main wheel in every replay. The separate site check sweeps the full aircraft along the flight path past the obstacle from **165 m to 167 m** and checks the runway edges and runway end.

The standard 0.50 s height hold ended with the aircraft reference point at **162.56–166.00 m**, before the entire aircraft had passed the far face. The obstacle replay records through **14 s**, which gives the sweep a longer trajectory while keeping the same climb and clearance criteria. The **0.05 m** tolerance applies to the distance at the first clear recorded sample. The replay also compares the crossings between samples and the distance where the whole aircraft is beyond the obstacle.

| Wake model | Late-roll power | First recorded 15 m clearance | Smallest sampled height above obstacle |
| --- | ---: | ---: | ---: |
| Advancing flow | 122.5 W | 155.01 m | 0.99 m |
| Advancing flow | 105 W | 158.27 m | 0.66 m |
| Static-air | 122.5 W | 154.84 m | 1.01 m |
| Static-air | 105 W | 157.81 m | 0.70 m |

All **8/8** sweeps cleared the runway and obstacle. The last part cleared the far face at a reference distance of **168.12 m**, about **12.79–12.91 s** after the start. The largest step-size difference was **0.095 mm** at the recorded 15 m crossing and **1.13 mm** at the interpolated crossing, both below the **50 mm** tolerance. These are offline calm-air results for the modeled trainer. **Problem 4 stays open** because the installed wake, tire grip and steering authority still lack trainer measurements. [Obstacle replay data](trainer-350w-obstacle-verification.json)

## What would settle Problem 4

| Check | Evidence needed |
| --- | --- |
| Powered wheel separation | Normal loads or contact timing at each wheel, pitch, speed, and power during the disputed part of the roll. Assess a bounce separately from sustained liftoff. |
| Tail and propwash | Airflow speed and direction at the wing and tail with the motor off and at measured RPM. At matching speed, angle and elevator position, compare tail force or pitching moment at two heights above the surface. |
| Power system | A matched propeller, motor, controller and battery with thrust, RPM, voltage and current recorded together. Use separate repeats to evaluate the fit. |
| Trainer validation | Identify the aircraft and hardware, and compare independent matched records with the model. For an existing takeoff recording, include wind, aircraft motion, and the timing and position of wheel separation. |

The full-tail swirl replay reached the limit of the lateral airflow model before rotation. The tail-only pitch excursion after liftoff remains a separate issue. Problem 4 stays open.

## Reproduce

From the AeroLab root, use the archived trainer tables and the pinned AeroSandbox environment. The installation runner writes its evidence and returns a failing status for a rejected case.

```powershell
python simulation/generate_trainer_installation.py simulation/data/trainer-installation-v1.json
node scripts/verify-trainer-installation.mjs ../../work/trainer-span-search
node scripts/benchmark-static-propeller.mjs ../../work/uiuc-apce-12x6/apce_12x6_static_0629od.txt docs/trainer-static-propeller-benchmark.json
node scripts/benchmark-trainer-installation.mjs ../../work/aerosandbox-env/Scripts/python.exe
node scripts/diagnose-trainer-wheel-separation.mjs ../../work/trainer-span-search
node scripts/verify-trainer-low-advance-wake.mjs ../../work/trainer-span-search
node scripts/benchmark-trainer-propwash-strength.mjs ../../work/trainer-propwash-strength ../../work/trainer-span-search
node scripts/verify-trainer-wake-redirection.mjs ../../work/trainer-span-search
python simulation/generate_trainer_swirl_polar.py simulation/data/trainer-swirl-polar-v1.json
node scripts/verify-trainer-wing-swirl.mjs ../../work/trainer-span-search
node scripts/verify-trainer-wing-swirl.mjs ../../work/trainer-span-search docs/trainer-wing-swirl-reduced-strength.json reduced
python simulation/generate_trainer_tail_swirl_polar.py simulation/data/trainer-tail-swirl-polar-v1.json
node scripts/verify-trainer-tail-swirl.mjs ../../work/trainer-span-search
node scripts/audit-trainer-fin-swirl.mjs ../../work/trainer-span-search
node scripts/verify-trainer-fin-swirl-transport.mjs ../../work/trainer-span-search
node scripts/audit-trainer-ground-yaw-authority.mjs ../../work/trainer-span-search
node scripts/verify-trainer-early-rudder.mjs ../../work/trainer-span-search
node scripts/diagnose-trainer-early-rudder-separation.mjs ../../work/trainer-span-search
node scripts/verify-trainer-ground-elevator.mjs ../../work/trainer-span-search
node scripts/verify-trainer-ground-elevator.mjs ../../work/trainer-span-search docs/trainer-ground-elevator-2p5-verification.json 2.5
node scripts/verify-trainer-ground-pitch-load.mjs ../../work/trainer-span-search
node scripts/check-trainer-ground-support.mjs ../../work/trainer-span-search
node scripts/verify-trainer-late-throttle.mjs ../../work/trainer-span-search
node scripts/verify-trainer-late-throttle.mjs ../../work/trainer-span-search docs/trainer-late-throttle-earlier-verification.json 6.5:0.35 6:0.30
node scripts/audit-trainer-rotation-throttle-rudder.mjs ../../work/trainer-span-search
node scripts/verify-trainer-rotation-sideslip.mjs ../../work/trainer-span-search
node scripts/verify-trainer-rotation-pitch-handoff.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-initial-climb.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-centerline.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-obstacle.mjs ../../work/trainer-span-search
```

The strength benchmark reads all six APC 12 × 6 forward-flow files named in its evidence report. Those files can be obtained from the [UIUC propeller data page](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html).
