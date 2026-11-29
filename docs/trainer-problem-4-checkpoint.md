# Problem 4 trainer weather runway and propulsion checkpoint

This checkpoint uses the **2.15 m span and 87.5% chord trainer** from the clearance study. It treats a change in the wind, a change in wheel resistance, and a change in propulsion as separate experiments. The wind and runway cases use the trainer solver. The propeller comparison uses a separately identified component with published wind-tunnel measurements. [Trainer reference](trainer-climb-limit-fix.md)

## 4a Wind and gusts

A **gust** is a temporary change in the wind. In each run the wind rises smoothly to the chosen strength and returns to its starting value. The vector is in world axes, with positive values pointing forward, right and down. The same wind drives the controller, the air loads and propeller inflow. It is evaluated during the solver's smaller steps as well as at the recorded samples. These are time-based pulses in fixed sea-level conditions. The pulse shape follows a documented one-minus-cosine profile. [NASA discrete gust profile](https://ntrs.nasa.gov/api/citations/20170003920/downloads/20170003920.pdf)

| Scenario | Peak change in wind | Change in distance to clear 15 m compared with calm |
| --- | ---: | ---: |
| Side gust from either side during the ground roll | 0.10 m/s | Under 1 mm |
| Headwind near rotation | 0.20 m/s | −0.24 m |
| Side gust from either side during climb | 0.18 m/s | Under 1 mm |
| Updraft during climb | 0.18 m/s | −0.26 m |
| Downdraft during climb | 0.18 m/s | +0.26 m |

All **seven gust scenarios** passed at both solver step sizes. Each completed the 15 s run, passed the runway and obstacle geometry checks, and returned to the existing centreline band. The largest change in the recorded 15 m clearance distance when the steps were halved was **0.09 mm**, within the **0.05 m** limit. The zero-gust run reproduced the calm trajectory exactly. The three baseline runs matched the previous calm and steady-crosswind results. A pulse between controller ticks changed the trajectory even though its wind was zero at both recorded ticks. A deliberately large updraft was rejected when it drove the angle of attack outside the supported range. [Gust verification](trainer-gust-verification.json)

The 350 W nose-wheel replays now feed field density and viscosity into aerodynamic loads and propeller forces. The pressure and temperature calculation is shared with the design lab. A separate wind profile grows smoothly with distance along the runway and height above it. The solver uses the local wind at controller updates and at the smaller integration steps.

| Field case | Result at both step sizes | Recorded distance to 15 m |
| --- | --- | ---: |
| Flat calm reference | Reproduced the archived trajectory and cleared the obstacle | 158.27 m |
| Side wind growing with distance and height | Passed the full aircraft sweep, with peak sampled wind of 0.095 m/s | 158.27 m |
| 27°C at a 450 m field elevation | Stopped on the supported yaw-rate limit about 8.05 m into the roll | — |

The wind profile is an engineering test input. Turbulence levels and terrain effects require further evidence. These runs use the advancing-flow wake and 105 W late-roll setting from the calm obstacle check. [Field replay data](trainer-350w-field-verification.json)

The warm-field run was already turning back toward the centerline near **9 m/s**, with both the nose wheel and rudder at **+4°**. The follow-up trial eased nose-wheel steering when it reinforced a turn approaching the supported yaw rate. Steering could still act against the turn. The **11 m/s** trigger, actuator limits and aerodynamic support limits were used throughout.

Both warm-field replays with the taper passed the full aircraft sweep. The aircraft reached the 15 m height checkpoint at **163.15 m** and had about **0.15 m** of vertical margin at the tightest recorded sample over the obstacle. The recorded clearance distances differed by less than **0.01 mm** between step sizes, within the **0.05 m** tolerance. The taper was tested on this one field, wake, and power combination. [Warm-field steering replays](trainer-350w-warm-yaw-verification.json)

## 4b Runway and ground effect

The first runway comparison varied the **assumed wheel rolling resistance** in calm air on the same level runway. The estimated distance when the last wheel left the ground was **10.61 m**, **10.68 m**, and **10.80 m** at coefficients **0.020**, **0.035**, and **0.060** respectively. The higher setting used about **0.006 Wh** more energy through the handoff to climb than the nominal setting. All three agreed within the existing limits at both contact step sizes. The distance estimates use the smaller wheel-contact time bracket. The data also retain liftoff at the next recorded 10 ms sample. [Runway sensitivity runs](trainer-runway-sensitivity.json)

**Ground effect** is the change in aerodynamic forces when a wing flies close to the surface. In the main-wing model, it shortened estimated calm liftoff from **10.68 m** to **9.89 m** at the same wheel resistance. Both runs passed the geometry and step-size checks. Measured wheel resistance and trainer-specific aerodynamic validation remain open. [Ground-effect model and comparison](trainer-ground-effect.md)

The grade trial splits gravity into the part along the runway and the part pressing down on it. The runway, obstacle geometry and 15 m height are defined in that same runway-aligned frame. The **0.5% downhill** case passed both sweeps and reached the height checkpoint at **157.47 m**, about **0.81 m** earlier than the flat reference. The **0.5% uphill** release from idle rolled backward at startup, which the propeller inflow model rejected. This exposed the need to model an uphill launch from held brakes. [Grade replay data](trainer-350w-field-verification.json)

With an ideal brake holding the parked pose, the motor spent **20 ms** ramping to **5.4 W** before releasing. Both uphill replays then completed liftoff and passed the obstacle sweep at the **11 m/s** rotation setting. Recorded 15 m clearance was **158.84 m**, about **0.56 m** farther than the flat reference. Halving the steps changed it by **0.11 mm**, within the **0.05 m** tolerance. The brake hold is a modeled starting procedure for this grade. [Uphill replay data](trainer-350w-uphill-start-verification.json)

## 4c Propeller motor and battery

The first component benchmark uses the **APC Thin Electric 12 × 6** propeller. The model interpolates between the measured 3,040 and 5,007 RPM runs, then compares against the withheld 4,030 RPM run. Over **11** points within the shared range, average errors were **1.2%** for the thrust coefficient and **1.1%** for the shaft-power coefficient. Six points lay outside that range and received no prediction. [Component benchmark](propeller-component-benchmark.json) · [UIUC wind-tunnel data](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html)

Published downwash and wake-speed tests now supplement the static APC 12 × 6 data. A powered-wing test at advance ratio 0.248 supplied a closer reference for the shape of the wake across the propeller. The refined model still caused early wheel separation in all three trainer cases at both step sizes before the 11 m/s rotation trigger. [Tail, propwash and wheel separation](trainer-installation-checkpoint.md#low-speed-wake-refinement)

The modeled sideways shift of the wake past the wing and reflection from a flat runway changed the rejected ground rolls by under 0.002 m/s. All 18 runs still separated before rotation. The follow-up swirl model shifted lift from the right wing to the left and delayed separation in all three cases, with every run still below 11 m/s. Installed swirl and real runway flow remain unverified. [Wing and runway redirection](trainer-installation-checkpoint.md#wing-and-runway-redirection-during-ground-roll) · [Swirl across the wing](trainer-installation-checkpoint.md#propeller-swirl-across-the-wing)

Adding swirl on both tail surfaces pushed all three cases outside the modeled sideways-flow or yaw-rate limits around 8 m/s. With swirl added only to the horizontal tail, wheel separation occurred 0.16–0.34 m/s earlier than with wing swirl alone. Both step sizes agreed and the rotation trigger remains 11 m/s. Problem 4 stays open pending installed-tail evidence. [Tail-swirl checkpoint](trainer-installation-checkpoint.md#propeller-swirl-at-the-tail)

Published wake profiles guided two fin-only transport tests. The stronger decay and spreading reduced modeled fin yaw by about 43–45% at the matched 7.03 m/s sample. All 24 replays still reached the model’s lateral airflow limits before rotation, leaving early wheel separation unresolved for the full-tail model. [Fin transport sensitivity](trainer-installation-checkpoint.md#how-the-wake-weakens-and-spreads-before-the-fin)

The follow-up ground-roll audit found the nose wheel was lightly loaded by 7 m/s and unloaded before the yaw-rate rejection. In the weakest runs, the rudder began correcting an established turn and slowed it, with insufficient time to reach the aerodynamic table’s supported yaw rate at 8 m/s. [Rudder and nose wheel audit](trainer-installation-checkpoint.md#why-the-rudder-and-nose-wheel-cannot-recover-before-8-ms)

Starting the rudder at 3 m/s got every reduced-swirl replay past the yaw limit, including both wake trends and step sizes. The wheels then cleared at 8.96–9.32 m/s, ahead of the 11 m/s rotation trigger. Problem 4 stays open. [Earlier rudder test](trainer-installation-checkpoint.md#starting-the-rudder-earlier)

Contact substeps resolve the last wheel clearing at 8.92–9.27 m/s. At that point the propeller's faster airflow added 5.57–6.61 N, and the aircraft was pitching nose-up with the elevator centered. Both step sizes showed upward motion and enough upward force to exceed weight. The run stops at early separation. [Early wheel separation audit](trainer-installation-checkpoint.md#why-the-wheels-still-leave-early-with-the-rudder-at-3-ms)

A 1° nose-down elevator command held pitch close to level and delayed early separation. A 2.5° command reached the 11 m/s trigger in all twelve replays with only the nose wheel still on the runway. The runs subsequently stopped on yaw-rate or sideslip limits. [Ground-roll elevator trial](trainer-installation-checkpoint.md#testing-a-small-nose-down-elevator-command)

Pitch and wheel-load feedback kept pitch within 0.12° of level from 8 m/s, with early separation still occurring at 10.03–10.32 m/s. At 11 m/s the sampled near-level, three-wheel force balances still produced a nose-up torque. The full-power, three-wheel ground roll remains unresolved. [Pitch and wheel-load feedback](trainer-installation-checkpoint.md#elevator-feedback-from-pitch-and-wheel-loads)

Reducing power to 30% from 6 m/s let all twelve replays reach the 11 m/s rotation command with pitch feedback active. The 350 W combined case kept all three wheels loaded to the trigger at 105 W. Both 450 W cases unloaded a wheel first, and yaw or sideslip limits stopped each run before rotation was established. [Late throttle reduction](trainer-installation-checkpoint.md#reducing-throttle-late-in-the-ground-roll)

In the 350 W handoff, power started rising from 105 or 122.5 W at the rotation command and reached 180 W after the wheels cleared. The rudder tracked its commands and stayed within travel limits. Holding entry power kept one advancing-flow case below its yaw-rate limit through the matched observation window, while sideslip still exceeded the supported range in the other three cases. The nose turned back toward runway heading ahead of the flight path. [Rotation throttle and rudder audit](trainer-installation-checkpoint.md#the-350-w-throttle-and-rudder-handoff)

Adding sideslip feedback kept all eight 350 W replays within yaw-rate and sideslip limits for five seconds after the 11 m/s command. The wheels still cleared before the modeled main-wheel-loaded rotation checkpoint. [Sideslip feedback replays](trainer-installation-checkpoint.md#sideslip-feedback-during-rotation)

A bounded elevator ramp at the 11 m/s command then met the modeled rotation checkpoint in all eight 350 W replays. The nose lifted with both mains carrying load, and sideslip feedback stayed active. The test ended at rotation, leaving sustained takeoff open. [Pitch and elevator handoff](trainer-installation-checkpoint.md#pitch-and-elevator-handoff-at-rotation)

When the replays continued beyond rotation, the elevator ramp hit the modeled pitch-rate limit before the main wheels cleared. Handing back to pitch feedback earlier gave sustained liftoff in all eight replays at the same 11 m/s trigger. Leftward drift prevented the initial-climb checkpoint in both wake models, and the full-aircraft check recorded a side-boundary crossing in every tapered replay. Problem 4 remains open. [350 W liftoff and climb](trainer-installation-checkpoint.md#from-rotation-to-sustained-liftoff-and-initial-climb)

Ground-roll centerline guidance using a modeled steerable nose wheel reduced the worst sampled drift to about **0.70 m**. All eight 350 W replays completed sustained liftoff and initial climb with the full aircraft inside the runway-side corridor. Rudder-only guidance passed all four static-air cases and still drifted outside the corridor in advancing flow. The wheel steering and tire grip remain model assumptions. [Runway centerline guidance](trainer-installation-checkpoint.md#runway-centerline-guidance-during-the-ground-roll)

All eight nose-wheel replays then cleared the full **15 m obstacle** in the swept geometry check. Both wake models also met the **0.05 m** clearance-distance tolerance at the two step sizes. The **11 m/s** rotation trigger was used throughout. These calm-air replays leave **Problem 4** open. [Full-aircraft obstacle clearance](trainer-installation-checkpoint.md#full-aircraft-clearance-of-the-15-m-obstacle)

### Power-system coverage at the 350 W checkpoint

Only **170 of 2,979** recorded samples through initial climb fit both the RPM and airflow ranges of the six UIUC wind-tunnel runs. The solver reaches **8,819 RPM** during ground roll. The UIUC forward-flow measurements end at **6,044 RPM** and the separate static sweep ends at about **7,547 RPM**. At the 105 W rotation samples, the tunnel interpolation gives about **2.21 N** of thrust at **4,830 RPM** and the same forward airspeed. The solver gives **4.78–4.79 N** while assigning **89 W** of shaft power to that RPM, versus about **35 W** in the tunnel. The UIUC map has no supported interpolation bracket at the same shaft power and airspeed for either rotation schedule. [Coverage results](trainer-350w-power-coverage.json) · [UIUC APC 12 × 6 measurements](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html)

The battery check replays the recorded electrical demand at two assumed open-circuit voltages and resistances. The higher-sag pack reaches the assumed **13.2 V** floor and delivers **325 W** of motor-system input at peak demand with 5 W reserved for avionics. The lower-resistance pack delivers the requested **350 W**. Both cases use fixed controller and motor efficiencies. These are electrical sensitivity calculations on recorded demands, with no flight trajectory recalculated from them. [Power-system assumptions and results](trainer-350w-power-coverage.json)

### Published APC 12 × 6 data near 8,800 RPM

Czyż and colleagues measured thrust and torque with axial airflow. Reading the 6-inch-pitch markers in their 80% throttle series gives the approximate points below. The RPM is inferred using the test airspeed and the mean advance ratio from the thrust and torque plots. The comparison converts the coefficients to the replay density of **1.225 kg/m³**. Shaft power comes from the measured torque times rotational speed. The study's electrical power figures use voltage and current. The paper identifies an APC 12 × 6 and describes unreinforced nylon, so its match to APC's current fiberglass-composite Thin Electric 12×6E part is uncertain. [Wind-tunnel study, Table 2 and Figures 9–10](https://doi.org/10.3390/s22010002) · [APC 12×6E part](https://www.apcprop.com/product/12x6e/) · [APC material description](https://www.apcprop.com/product/b12x6e/)

| Tunnel airspeed | Approximate RPM | Thrust | Shaft power |
| --- | ---: | ---: | ---: |
| 5 m/s | 8,740 | 19.6 N | 368 W |
| 10 m/s | 8,680 | 17.5 N | 376 W |
| 15 m/s | 8,770 | 14.5 N | 372 W |

The eight 350 W replays contain **80 full-power samples** at **8,819 RPM**, all at axial airspeeds of **5.67–6.54 m/s**. Using the same airspeeds and RPM, the tunnel interpolation gives **19.5–19.8 N** at **382–385 W** of shaft power. The solver gives **15.8–16.3 N** at **297.5 W**. APC's published 12×6E vortex model gives **18.6–19.0 N** at **337 W**. At the same **297.5 W** and airspeed, the tunnel interpolation gives about **8,120 RPM** and **15.8–16.2 N**. The APC model gives about **8,460 RPM** and **16.9–17.4 N**. Both comparisons point to the assumed relationship between power and RPM. [Replay comparison](trainer-350w-high-rpm-propeller.json) · [APC performance predictions](https://www.apcprop.com/files/PER3_12x6E.dat)

By the **11 m/s** rotation command the replays had reduced power and were at **4,830–5,217 RPM**. The 10 and 15 m/s tunnel points show what that propeller did near 8,800 RPM at those speeds. The matched full-power comparison uses the earlier segment of the roll. **Problem 4 stays open** for actual propeller identity, motor and battery loading, and installed wake measurements.

### Installed wake and electrical loading during the full-power roll

The laboratory study also published electrical input from voltage times current. Combining that curve with its measured shaft torque gives an estimated **462–465 W** of motor and speed-controller input at the replay's **8,819 RPM** and **5.67–6.54 m/s**. At the replay's **297.5 W shaft load**, the reference setup instead implies about **8,120 RPM** and **352–353 W** of electrical input. Both values are normalized to the replay air density. The tunnel setup used a bench supply. An independent APC 12×6E static test with a 3S flight pack measured **11.19 V and 34.8 A** at **8,040 RPM**, about **389 W** of electrical input in still air. Each dataset covers its own motor and controller. [Tunnel measurements, Figures 9–11 and equation 23](https://doi.org/10.3390/s22010002) · [Precision Aerobatics battery bench](https://www.precisionaerobatics.com/pdf/Thrust%2030%20Data%20Sheet.pdf)

The audit reproduced **80 full-power states** from both wake models, both late-roll settings and both contact step sizes. It recalculated the installed wake on those same states, carrying the measured thrust and shaft-power estimate into the existing wake model. At fixed shaft power, the lower RPM raised torque from **0.322 to 0.350 N·m**. Peak forward wake speed changed by less than **0.05 m/s**. The modeled left-turning moment from swirl at the fin grew by **0.097–0.099 N·m** with the advancing-flow wake and **0.064–0.065 N·m** with the static-air wake. That is about **8%** in either model. The installed-wing benchmark samples the wake about **1.7 propeller diameters** aft and at a higher advance ratio. The modeled fin is about **4.58 diameters** aft. [Matched-state wake results](trainer-350w-installed-power.json) · [Powered-wing measurements](https://www.eucass.eu/doi/EUCASS2019-0147.pdf)

| Illustrative pack | Loaded pack voltage and current | Motor-system input | Estimated RPM | Estimated thrust |
| --- | --- | ---: | ---: | ---: |
| Lower resistance | 15.91 V, 22.32 A | 350 W | 8,097–8,108 | 15.7–16.1 N |
| Higher sag | 13.20 V, 25.00 A | 325 W | 7,915–7,926 | 14.8–15.3 N |

These pack estimates use the existing assumed battery limits with 5 W for avionics and the measured tunnel electrical curve. These were fixed-state checks of the full-power segment. The measured overlap for this analysis leaves rotation and the rest of the departure outside its scope. **Problem 4 stays open** for matched battery and drive measurements and installed wake measurements at the wing and tail. [Electrical and wake comparison data](trainer-350w-installed-power.json)

### Lower-RPM, higher-sag takeoff replays

The replay asks whether the same takeoff still works when the battery voltage drops under load and the propeller spins more slowly. The assumed pack has **15.2 V** open-circuit voltage and **0.08 Ω** of resistance. At the **13.2 V** floor it supplies **25 A**, or **330 W**, of which **5 W** goes to avionics and **325 W** to the motor and controller. The solver carries the resulting thrust and torque through the aircraft and wake calculations at each step. It blends back to the original propeller model near the edges of the published test range. Rotation and climb still rely mainly on that original model.

The test uses both fin wake models and both late-roll settings from the obstacle checkpoint, with ground steps of **0.50 and 0.25 ms** and corresponding air steps of **2.50 and 1.25 ms**. It keeps the **11 m/s** rotation trigger and the **0.05 m** step-size tolerance for clearance distance. The clearance check includes the whole aircraft and follows it through the far edge of the finite obstacle.

All **eight** calm-air replays passed. In the part of the full-power roll covered by the published data, propeller speed was **7,909–7,928 RPM**, compared with **8,819 RPM** in the previous replay. Liftoff followed rotation at **11.20–11.22 m/s**. Each combination below gave the same recorded clearance distance to two decimal places at both step sizes. The height checkpoint is the downrange position when the **lowest part of the aircraft** reaches **15 m**.

| Fin wake model | Late-roll motor input | Recorded distance to 15 m | Change from previous replay |
| --- | ---: | ---: | ---: |
| Advancing flow | 105 W | 158.18 m | −0.09 m |
| Advancing flow | 122.5 W | 154.91 m | −0.10 m |
| Static air | 105 W | 157.86 m | +0.04 m |
| Static air | 122.5 W | 154.96 m | +0.12 m |

Halving the step size shifted the interpolated 15 m crossing by at most **0.87 mm**. The smallest vertical margin in the recorded samples over the obstacle was **0.66 m**. **Problem 4 stays open.** The pack settings are assumptions, and published propeller data leave the trainer's installed wake, motor and battery, and takeoff behaviour unmeasured. [Full replay results](trainer-350w-bench-power-replays.json)

### Propeller loads during rotation and climb

The new replay estimates how fast the propeller spins and how much it pulls from the available shaft power and the airspeed through the propeller. Near rotation it blends in two wind-tunnel runs for the APC Thin Electric 12 × 6 at **5,007 and 6,044 RPM**. Around climb, the replay uses APC's published propeller predictions where the two wind-tunnel runs lack a shared range. The higher-sag battery model and the assumed **85%** electrical-to-shaft efficiency still supply the power for this comparison. [UIUC wind-tunnel data](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html) · [APC propeller predictions](https://www.apcprop.com/files/PER3_12x6E.dat)

At **11 m/s** and **89.25 W** of shaft power, the tunnel interpolation gives about **5,802 RPM** and **5.84 N** of thrust. At **15 m/s** and **166.6 W** of shaft power, APC's model gives **7.44 N**, about **18% higher** than the **6.32 N** digitized from a separate tunnel test at the same speed and power. The exact propeller part match in that second study is uncertain. [Czyż et al., Figures 9–10](https://doi.org/10.3390/s22010002)

The first test blends by propeller airspeed between **9.5 and 10.75 m/s**. The follow-up holds the previous loads through the ground roll, then blends over **0.20 s** from the actual **11 m/s** rotation command. This second test isolates rotation and climb. A physical propeller responds to airflow and power throughout the takeoff, so suitability for the whole departure also depends on the ground-roll test.

In the airspeed-only test, six runs separated before the rotation command, at **10.97–11.01 m/s**. The two static-air runs at 105 W lifted after the command before the solver confirmed nose-up rotation with the main wheels still loaded. They later left the supported aerodynamic range without handing off to the climb controller. Neither wake model passed this test at either step size.

All **eight** rotation-handoff replays passed the full-aircraft obstacle check. The wind-tunnel interpolation contributed briefly around rotation, with up to **14%** weight in the applied propeller estimate. The climb samples all used the APC prediction.

| Fin wake model | Distance to 15 m at 105 W late roll | Distance to 15 m at 122.5 W late roll |
| --- | ---: | ---: |
| Advancing flow | 156.61 m | 153.69 m |
| Static air | 156.29 m | 153.39 m |

The aircraft reached 15 m **1.23–1.57 m sooner** than in the preceding higher-sag replays. The largest step-size difference was **0.004 m**, within **0.05 m**. The smallest vertical margin in the recorded samples over the obstacle was **0.82 m**. All **237** AeroLab regression tests passed. **Problem 4 stays open** for the pre-rotation loads and for measurements of the installed propeller, drive system and wake. [Both replay sets and input hashes](trainer-350w-forward-propeller-replays.json)

### Why the wheels unload with the refined propeller curve

At **10.9 m/s**, changing only the curve at the same aircraft pose, power and control positions adds **0.99–1.07 N** of mostly forward thrust. The upward component of that direct increase is below **0.001 N**. The fastest part of the modeled propwash speeds up by **0.89–0.97 m/s**, adding **0.44–0.46 N** of upward force. The main wing accounts for **0.38–0.40 N** and the horizontal tail adds **0.056–0.062 N**. The wake's nose-up moment decreases by **0.021–0.027 N·m** at those same poses.

On the actual refined trajectories, the fuselage is within **0.005°** of level at the last wheel's separation. At that instant, upward force exceeds weight by **0.075–0.181 N**. Evaluating the original curve and wake at the identical pose would leave upward force **0.23–0.37 N** short. The table shows how much force is still pressing each wheel onto the runway just before separation. A wheel can reach zero load while it is still touching the runway.

| Fin wake model | Late-roll power | Original wheel loads at 10.9 m/s, left / right / nose | Refined wheel loads at 10.9 m/s, left / right / nose | Last wheel clear |
| --- | ---: | ---: | ---: | --- |
| Advancing flow | 105 W | 0.363 / 0.230 / 0.042 N | 0.121 / 0.059 / 0.026 N | Left main at 11.013 m/s, before command |
| Advancing flow | 122.5 W | 0.256 / 0.134 / 0.015 N | 0 / 0 / 0 N | Left main at 10.954 m/s, before command |
| Static air | 105 W | 0.294 / 0.303 / 0.040 N | 0.082 / 0.087 / 0.040 N | Nose at 11.023 m/s, before rotation was established |
| Static air | 122.5 W | 0.190 / 0.200 / 0.015 N | 0 / 0 / 0.025 N | Nose at 10.982 m/s, before command |

The values shown use the **0.50 ms** ground step. The **0.25 ms** runs had the same outcomes, changed any matched wheel load by less than **0.0002 N**, and moved the refined separation point by at most **2.8 mm**. The controller checks the **11 m/s** trigger every **10 ms**, so a wheel can clear just above 11 m/s before the next command.

Keeping the original wake and changing direct propeller loads alone preserved nose-up rotation with the main wheels still loaded in **all eight** replays. Changing the wake alone reproduced the refined model's early wheel separation in **all eight**. The modeled wake lifts the aircraft off almost level, ahead of the intended nose-up motion. This audit ends at first all-wheel separation. The **0.05 m** clearance tolerance still applies to the full-flight checks. **Problem 4 stays open** for installed-wake evidence and the pre-rotation load mismatch. [Ground-roll loads, wheel events and isolation runs](trainer-350w-forward-wheel-separation.json)

### Published wake profiles at the main wing

The earlier wake model faded back to an almost flat profile near the trainer's late ground-roll conditions. The powered-wing tunnel maps show a slower center and a faster ring at advance ratios **0.40 and 0.60**. The trainer runs at roughly **0.35–0.37** near separation, so the test interpolates with the existing **0.25** map. It averages around the propeller axis and scales the profile to the same modeled axial momentum. The new profile is used only where airflow is sampled for the main wing. The thrust curve, tail and fin models and 11 m/s rotation trigger are shared with the previous test. [Leng et al., Figure 5](https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=4)

Across the three reserved radii in each new map, the error in the ratio of local to incoming airflow was **0.050** at advance ratio 0.40 and **0.029** at 0.60. A flat comparison gave **0.157** and **0.149**. Those checks compare points within each survey. The survey plane is **1.7 propeller diameters** behind a different, smaller propeller, and the test wing sits at the propeller center height. The trainer wing samples are roughly **1.4 diameters** back and above the propeller center. Applying the averaged shape to that geometry is an assumption.

At the same **10.9 m/s** aircraft pose and controls, the revised distribution raises the peak propwash sampled on the wing by **0.86–0.96 m/s** and adds **0.116–0.123 N** of upward force. More of the faster ring crosses the inner wing. All eight runs clear their last wheel before the rotation command. The table shows the contact substep at which the last wheel clears.

| Fin wake model | Late-roll power | Previous separation | Separation with measured profile |
| --- | ---: | ---: | ---: |
| Advancing flow | 105 W | 11.013 m/s | 10.974 m/s |
| Advancing flow | 122.5 W | 10.954 m/s | 10.913 m/s |
| Static air | 105 W | 11.023 m/s | 10.985 m/s |
| Static air | 122.5 W | 10.982 m/s | 10.930 m/s |

The table uses the **0.50 ms** contact step. The **0.25 ms** runs gave the same outcomes and changed the refined separation speeds by at most **0.0006 m/s**. All **33** targeted regression tests passed. The **0.05 m** tolerance remains the requirement for full-flight clearance. **Problem 4 stays open.** The published profiles show how the airflow is distributed. Absolute airflow and loads over the installed trainer wing near the runway still need evidence. [Digitized profiles and ground-roll replays](trainer-350w-wing-wake-profile.json)

### How much faster the inner-wing air could be

The benchmark uses APC 12×6E thrust measurements at the replay's airspeed and RPM. It interpolates the ITA open-section curves and includes the UIUC measurement estimate wherever that dataset brackets the RPM. The 122.5 W case at **10.9 m/s** spins at roughly **6,059 RPM**, just beyond the **6,044 RPM** UIUC run, so its thrust range comes from ITA. The uncertainty allowance covers the ITA paper's stated maximum thrust-coefficient uncertainty and approximate figure reading. [ITA open-section tests, Figures 9–11](https://doi.org/10.1007/s40430-026-06840-6) · [UIUC thrust measurements](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html)

Deters et al. compared a load cell with a pressure-based wake estimate for a separate propeller. The probe recovered about **87%** of the load-cell reading at **one diameter** downstream and **79%** at **two diameters**. The trainer's wing samples lie about **1.4 diameters** back. The benchmark uses those percentages as sensitivity cases alongside the original full-momentum estimate, distributed using the powered-wing tunnel profile. These percentages describe what that test recovered from the wake. Transferring them to the trainer is an assumption. [Deters et al., Tables 1 and 3](https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf#page=18) · [Leng et al., Figure 5](https://www.eucass.eu/doi/EUCASS2019-0147.pdf#page=4)

| Late-roll input at 10.9 m/s | Thrust range | Average airspeed added over inner wing | Peak airspeed added |
| --- | ---: | ---: | ---: |
| 105 W | 5.05–5.94 N | +3.32–4.55 m/s | +4.32–5.87 m/s |
| 122.5 W | 6.00–6.97 N | +3.82–5.14 m/s | +4.98–6.66 m/s |

The inner wing averages cover the modeled stations within one propeller radius of the centerline on each side. Both wake models and both step sizes gave the same ranges at the precision shown. The replay's modeled mean increases, **4.51 m/s** and **4.87 m/s**, sit near the upper ends. Reconstructing the original sampling positions from pitch and wheel gaps matched its peak wake speed within **0.033 m/s** across the 10.75 and 10.9 m/s snapshots.

The runway test compared no reflection with the existing ideal flat-wall reflection. Neither produced reflected flow at the inner-wing stations with the hub about **0.57 propeller diameters** above the runway. Ground vortices and the real runway boundary layer could still change the flow. The Delft measurements used an isolated eight-bladed propeller at **2.7 m/s**, so they inform that limitation without supplying a correction for this trainer. The bounds apply to these fixed poses. The **11 m/s** trigger and **0.05 m** full-flight clearance tolerance remain in place, and **Problem 4 stays open**. [Delft ground-vortex measurements](https://doi.org/10.1007/s12650-017-0439-1) · [Fixed-state wake bounds and source data](trainer-inner-wing-wake-bounds.json)

### Takeoffs at the inner-wing propwash bounds

The **lower bound** combines the lower thrust estimate used to calculate airflow over the wing with **79%** of the original axial momentum. The **upper bound** uses the higher thrust estimate and **100%** of the original axial momentum. Both use the same higher-sag battery and refined propeller curve for the actual force on the aircraft. The tail and fin keep their existing wake calculations. Each wing adjustment blends in between **9.5 and 10.75 m/s**, holds the nearest thrust ratio above the last measured comparison at **10.9 m/s**, and fades back to the existing wing wake over **0.20 s** after the **11 m/s** rotation command. These transitions let us test the measured-data bounds through a changing roll. They are assumptions about the shape of the transition.

All **eight lower-bound** runs had positive load on each wheel when rotation was commanded. The three wheels carried **0.13–0.39 N** in total at that moment. The nose rose while the main wheels still carried load, followed by liftoff at **11.232–11.250 m/s** and complete passage of the obstacle. All **eight upper-bound** runs lost their last wheel contact at **10.840–10.979 m/s**, ahead of the rotation command. Their ground-only trajectories have no 15 m clearance result.

| Fin wake model | Late-roll power | Total load at 10.75 m/s, lower / upper | Last wheel clear, lower / upper | Lower-bound distance to 15 m |
| --- | ---: | ---: | ---: | ---: |
| Advancing flow | 105 W | 1.28 / 0.54 N | 11.232 / 10.967 m/s | 154.78 m |
| Advancing flow | 122.5 W | 1.03 / 0.10 N | 11.250 / 10.840 m/s | 151.85 m |
| Static air | 105 W | 1.28 / 0.55 N | 11.233 / 10.979 m/s | 154.27 m |
| Static air | 122.5 W | 1.04 / 0.12 N | 11.242 / 10.848 m/s | 152.06 m |

The table uses the **0.50 ms** ground step and **2.50 ms** air step. The **0.25 ms** ground and **1.25 ms** air steps gave the same outcome in all eight pairs. The largest shift was **0.00061 m/s** in liftoff speed and **0.00165 m** in interpolated clearance distance. All lower-bound pairs met the **0.05 m** clearance tolerance. The 33 targeted regression tests passed. **Problem 4 stays open** because the model supports both outcomes within the published-data range and the trainer's installed wake is still unmeasured. [Per-wheel loads and complete replays](trainer-350w-wing-wake-bound-replays.json)

### Where early liftoff begins

The test interpolates both inputs to the main-wing wake between the earlier bounds. For example, **50%** is halfway between their wake-driving thrust ratios and retained momentum. Direct propeller thrust, tail wake, the controller and both late-roll power schedules use the existing models. Each replay uses its matching ground state near **9.2 m/s**, before any of the new wake settings take effect. It stops at the first all-wheel separation. A second outcome distinguishes clearing the runway after the command but before the nose has risen with the main wheels still loaded.

The initial sweep tested **25%, 50%, and 75%**. A midpoint run then narrowed each interval where the wheels started to separate before the rotation command. Each interval below runs from the last tested level that avoided that outcome to the first tested level that produced it.

| Fin wake model | Late-roll power | Liftoff before nose-up rotation was established | Liftoff before the rotation command |
| --- | ---: | ---: | ---: |
| Advancing flow | 105 W | 50–75% | 75–87.5% |
| Static air | 105 W | 50–75% | 75–87.5% |
| Advancing flow | 122.5 W | 25–37.5% | 37.5–50% |
| Static air | 122.5 W | 25–50% | 50–62.5% |

At the first tested early-liftoff setting for each case, average propwash over the inner wing added **4.30–4.55 m/s** at the **10.75 m/s** checkpoint. The wheels held **0.60–0.74 N** in total there and unloaded later in the roll. At **87.5%**, the static-air 105 W case separated at **11.007 m/s** before the controller's next **10 ms** update. This is why the result is assessed against the actual command.

The two endpoint checks reproduced the archived rotation and separation events exactly. The **32 intermediate replays** gave the same outcome at the **0.50 ms** and **0.25 ms** ground steps, and the largest difference in liftoff speed was **0.00061 m/s**. All 33 targeted regression tests passed. The **11 m/s** trigger and **0.05 m** full-flight clearance tolerance remain in force. This sweep tests the onset of liftoff. **Problem 4 stays open** because these intervals depend on the two estimated wake inputs and the trainer's installed airflow remains unmeasured. [Propwash levels, wheel loads and separation events](trainer-350w-wing-wake-onset.json)

### Clearance at the strongest tested levels with normal rotation

The continuation uses **50% at 105 W** and **25% at 122.5 W** in both fin wake models. The full replays start from rest and check rotation, wheel loads at the command, and the last wheel leaving the ground against the archived onset results. The 15 m checkpoint uses the lowest part of the aircraft. The finite obstacle check follows the whole aircraft through the far edge.

All **eight** runs reproduced the ground events exactly, established nose-up rotation, lifted at **11.209–11.245 m/s**, and cleared the obstacle with the whole aircraft. In the **122.5 W** runs, both main wheels carried zero normal load at the command even though they still touched the runway. The solver confirmed nose-up rotation **70 ms** later with a main wheel loaded, followed by all-wheel separation.

| Fin wake model | Distance to 15 m at 105 W and 50% | Distance to 15 m at 122.5 W and 25% |
| --- | ---: | ---: |
| Advancing flow | 157.86 m | 151.85 m |
| Static air | 157.70 m | 152.06 m |

The table shows the recorded clearance distances, which agree at the displayed precision at both step sizes. Halving the ground and air steps shifted the interpolated 15 m crossing by at most **0.00561 m**, within the **0.05 m** tolerance. The smallest recorded vertical margin over the obstacle was **0.69 m**. Each run held the 15 m height for at least **1.81 s**. All **33** targeted regression tests passed. **Problem 4 stays open** because the installed wake and the small wheel-load margins have no trainer measurements. [Full clearance replays and time-step comparisons](trainer-350w-wing-wake-clearance.json)

### Keeping both main wheels loaded at 122.5 W

The ground-roll check tests **20%, 15%, and 10%** of the same propwash range at **122.5 W**. It repeats the **25%** reference and tests one intermediate setting to narrow the transition. Each run checks the individual wheel loads at the **11 m/s** rotation command and checks for any earlier unloading at the contact substeps. The replay continues through the last wheel leaving the runway.

**10%** was the highest tested setting that kept both main wheels loaded through the command in both wake models and at both step sizes. At **12.5%**, the right main unloaded in the advancing-flow cases and the left main unloaded in the static-air cases. At 15% at least one main unloaded in every case. At 20% and 25% both mains unloaded in every case.

| Fin wake model | Left / right main load at 10% | Left / right main load at 12.5% |
| --- | ---: | ---: |
| Advancing flow | 0.0300 / 0.0051 N | 0.0194 / 0 N |
| Static air | 0.0074 / 0.0116 N | 0 / 0.0036 N |

The table shows the **0.50 ms** step. The **0.25 ms** step gave the same outcomes, and the largest change in any main-wheel load at the command was **0.00004 N**. All 20 runs established nose-up rotation and lifted off. At 10%, the last wheel cleared at **11.240–11.248 m/s**. All **33** targeted regression tests passed.

The lightest main wheel at 10% carried just **0.0051 N** at the command. The result meets the modeled contact criterion. **Problem 4 stays open** while the installed wake and wheel loads lack trainer measurements. The **0.05 m** tolerance still applies to a separate full-flight clearance check. [Main-wheel loads and unloading events](trainer-350w-main-wheel-load.json)

### Full-aircraft clearance at 10% and 122.5 W

The continuation starts from rest in both fin wake models. It compares the wheel loads and the exact rotation and liftoff events against the ground-roll replays, then checks the lowest aircraft point at **15 m** and sweeps the whole aircraft through the far side of the finite obstacle.

All **four** replays passed. Both main wheels carried positive load through the **11 m/s** command, with no earlier unload event, and liftoff occurred at **11.240–11.248 m/s**. The recorded distance to 15 m was **152.01 m** with the advancing-flow wake and **152.06 m** with the static-air wake. Both ground/air step pairs (**0.50/2.50 ms** and **0.25/1.25 ms**) agree at that precision.

Halving the steps shifted the estimated crossing by at most **0.00033 m**, within the **0.05 m** tolerance. The smallest sampled vertical margin while over the obstacle was **1.31 m**. All runs stayed above the 15 m threshold for **2.29 s**, and all **33** targeted regression tests passed. **Problem 4 stays open** for installed-wake and wheel-load measurements. [Full clearance replays and step-size checks](trainer-350w-main-wheel-clearance.json)

### Small crosswinds at 10% propwash and 122.5 W

These replays use the existing **0.10 m/s** crosswind from each side, separately. The wind is steady from rest through climb. The aircraft sees air moving over the runway and the wheels still react to the stationary runway. Each direction uses both fin wake models, with ground/air steps of **0.50/2.50 ms** and **0.25/1.25 ms**. The test checks main-wheel loads through the **11 m/s** command, liftoff, the full-aircraft obstacle and runway limits, and centreline recovery through **15 s**. [Existing crosswind setup](flight-crosswind-takeoff.md)

All eight runs kept both main wheels loaded through the command and established nose-up rotation. The lightest main wheel carried **0.0235 N** at the command. The last wheel cleared at **11.209–11.223 m/s**. Both step sizes agreed on the outcome in each case.

| Fin wake model | Wind from | Distance to 15 m | Crosswind result |
| --- | --- | ---: | --- |
| Static air | Left | 155.30 m | Cleared the obstacle and met the centreline check |
| Static air | Right | 155.21 m | Cleared the obstacle and met the centreline check |
| Advancing flow | Left | — | Stopped as heading exceeded the climb limit |
| Advancing flow | Right | 155.38 m | Cleared the obstacle and settled onto the centreline band after the deadline |

With the advancing-flow wake and wind from the **left**, the aircraft lifted about **1.20 m left** of the centreline. On entry to the climb solver, its heading was **3.22° left** of the runway heading, outside the **3°** limit. At that point its centre was **1.59 m left** of the centreline. With wind from the **right**, the advancing-flow cases finished about **4.8 mm** from the centreline, and first settled in the position and sideways-speed band **6.17 s** after climb entry. The existing deadline is **6.00 s**.

The six runs that reached clearance all passed the finite-obstacle sweep. Halving the steps shifted clearance distance by at most **0.00108 m** in those three pairs, within the **0.05 m** limit. All **36** targeted regression tests passed. **Problem 4 stays open** for the advancing-flow departure and trainer measurements. [Crosswind wheel loads, departure and clearance data](trainer-350w-main-wheel-crosswind.json)

### Why the advancing-flow replay stops at climb entry

Both replays with wind from the left enter the climb **0.215° past the 3° heading limit**. The first climb evaluation rejects the incoming pose at **3.33 s**, before the controller completes a step. Bank is about **0.13° left** and the aircraft centre is **1.587 m left**, both inside their limits of **3°** and **2 m**.

| Ground / air step | Offset at 11 m/s command | Offset at last wheel separation | Offset at climb entry | Heading at climb entry |
| --- | ---: | ---: | ---: | ---: |
| 0.50 / 2.50 ms | 1.13728 m left | 1.20105 m left | 1.58702 m left | 3.21507° left |
| 0.25 / 1.25 ms | 1.13732 m left | 1.20109 m left | 1.58709 m left | 3.21515° left |

- **Ground roll.** By about **3 m/s**, the nose already points **2.77° left** while the steering is at its **4°** right limit and the rudder has yet to move. At about **7 m/s**, the rudder asks for **4.41°** right and reaches its **4°** limit. It hits that angle limit on **76** ground-roll ticks and its movement-rate limit on **6**. At the same pose, power, and controls, changing only to the static-air fin wake reduces the left yawing moment by **0.33 N·m** at 7 m/s. Full replays with the advancing-flow wake reach the rotation command about **0.75 m left in calm air**, **0.46 m left with wind from the right**, and **1.14 m left with wind from the left**. The static-air wake with wind from the left reaches the command just **8 mm left**.
- **Rotation and handoff.** The nose wheel is unloaded at the command, leaving its **4°** steering deflection with zero yaw moment. Rotation ends ground centreline steering and enables sideslip feedback. At the first rotation tick that feedback asks for a leftward yaw correction to align the nose with the air-relative path, and right rudder drops from **2.08° to 1.82°**. The heading briefly improves to **2.88° left** at wheel separation, then falls to **3.215° left** before the climb handoff while the aircraft is still moving **0.73 m/s left**. The rudder hits neither limit during rotation or the airborne transition.
- **Climb entry.** The path controller asks for its maximum **2° right bank**, and the first rudder command changes from **1.516° to 1.519° right**. The entry limit stops the replay before either correction acts.

The audit preserves the **11 m/s** trigger and the **0.05 m** clearance-distance tolerance. These are model replays. **Problem 4 remains open**, including installed wake and trainer validation. [Replay traces and yaw moments](trainer-350w-climb-entry-yaw-audit.json)

### Gradual sideslip feedback from rotation into climb

The experiment started the feedback at zero when the trainer reached the **11 m/s** rotation command and used a smooth rise to full strength over **0.35 s**, **0.75 s**, or **1.10 s**. The ramp kept the same clock through wheel separation and climb entry. The ground roll up to the command reproduced the archived rotation state and wheel loads exactly.

| Rise time | Heading at climb entry with wind from the left | Time accepted in climb | First limit reached |
| --- | ---: | ---: | --- |
| Immediate feedback | 3.215° left | 0 s | 3° heading |
| 0.35 s | 2.767° left | 0.11 s | 3° heading |
| 0.75 s | 2.111° left | 0.40 s | 3° heading |
| 1.10 s | 1.750–1.751° left | 0.59 s | Departure-side boundary |

These results are for the advancing-flow fin wake. Both ground/air step pairs (**0.50/2.50 ms**, **0.25/1.25 ms**) agree. The 1.10 s ramp starts climb with **62%** of the sideslip feedback active and a **1.25°** heading margin. The trainer is still **1.59 m left** and moving left at **0.71 m/s**. The full-aircraft sweep flags the wing at the departure boundary at **3.77 s**. The solver subsequently stops at the **2 m** centreline offset limit at **3.92 s**, with heading still inside **3°**. The time accepted in climb counts complete solver ticks, including ticks after the separately detected wing-boundary event.

The 1.10 s ramp passed the full checks in calm air for both wakes and in both crosswinds for the static-air wake. The advancing-flow wake with wind from the right cleared the full **15 m** at **155.24 m** but settled onto the centreline after **6.20–6.21 s**. The deadline is **6.00 s**, and the immediate-feedback run settled in **6.17 s**. Among pairs that reached clearance, the largest distance change with finer steps was **0.00120 m**, inside the **0.05 m** tolerance.

The ramp was tested in the research replays. The earlier ground-roll drift remains the limiting issue for the advancing-flow case with wind from the left. All **36** targeted regression tests passed. **Problem 4 remains open.** [Sideslip blend replay data](trainer-350w-sideslip-blend.json)

### Earlier rudder assistance with nose-wheel steering

The earlier replay started ground rudder at **3 m/s**. This test tried **2.5**, **1.5**, and **0.5 m/s** with the existing rate-limited nose-wheel steering. The **1.10 s** sideslip ramp and **11 m/s** rotation command stayed in place. We screened both fin wakes with **0.10 m/s** wind from the left at ground/air steps of **0.50/2.50 ms** and **0.25/1.25 ms**.

| Rudder starts at | Advancing-flow offset at rotation | Static-air offset at rotation |
| --- | ---: | ---: |
| 3.0 m/s | 1.137 m left | 0.008 m left |
| 2.5 m/s | 0.729–0.730 m left | 0.0048 m left |
| 1.5 m/s | 0.084 m left | 0.0024 m left |
| 0.5 m/s | 0.010 m left | 0.0015 m left |

All three earlier settings kept both main wheels loaded through the rotation command and completed the takeoff handoff in the screening cases. **0.5 m/s** had the smallest worst ground-roll offset across both wakes and both steps, **3.1 cm**, and was chosen for the full replays.

At **0.5 m/s**, nose-wheel steering and rudder kicked in on the same controller tick in the advancing-flow case with wind from the left. The rudder began correcting when the nose pointed about **0.46° left**. The actuator clipped the first request to its **4°** travel limit and moved **0.6°** in the first tick. At climb entry, the centre was **5.4 mm right** of the centreline and heading was **0.143° left**. The 3 m/s baseline entered climb **1.59 m left** and flagged wing contact at the departure boundary.

| Condition | Advancing-flow distance to 15 m | Static-air distance to 15 m |
| --- | ---: | ---: |
| Calm | 151.91 m | 151.94 m |
| Wind from the left | 155.16 m | 155.14 m |
| Wind from the right | 155.12 m | 155.16 m |

All **12** full replays passed. All eight crosswind replays were in the centreline recovery band from the first recorded climb sample and stayed there. The smallest main-wheel load at the **11 m/s** command was **0.0066 N**, so the lightest wheel was close to unloading. Halving the steps changed measured clearance distances by at most **0.00157 m**, within the **0.05 m** tolerance. All **36** targeted regression tests passed. **Problem 4 stays open** for validation of the installed wake, low-speed rudder response and wheel loads on a matching trainer. [Earlier rudder replay data](trainer-350w-early-rudder-steering.json)

### Main-wheel load at the rotation command

The calm-air static-wake replay produced the **0.0066 N** load at the left main wheel. At the **2.69 s** command tick, airflow supplied **22.305 N** upward against **22.372 N** of weight, leaving the gear to carry only **0.061 N**. The left wheel spring contributed **0.0949 N**, and damping as the strut extended subtracted **0.0884 N** from the contact force. The right main carried **0.0084 N** and the nose wheel carried **0.0464 N**. The finer ground step reproduced the same pattern and a **0.00658 N** left main load.

We added a small offset to the controller's pitch target, blending it in from **8.75 to 10.75 m/s** during ground roll. The existing rotation logic took over at the **11 m/s** trigger. The **0.5 m/s** rudder start and **1.10 s** sideslip ramp stayed in place.

| Pitch target offset | Lightest main wheel at the command across the four calm replays |
| --- | ---: |
| −0.20° | 0 N |
| −0.10° | 0 N |
| 0° | 0.00656 N |
| +0.10° | 0.02354 N |
| +0.20° | 0.01375 N |

Both nose-down settings brought the static-wake main-wheel loads to zero by the command while the tyres were still geometrically touching the runway. The **+0.10° nose-up target offset** shifted load from the nose wheel to the mains in calm air. The nose wheel dropped from **0.0464 N** to **0.0064 N** and the lightest main rose from **0.0066 N** to **0.0235 N**.

The **+0.10°** offset passed all **12** full replays in calm air and both **0.10 m/s** crosswinds. Both main wheels stayed loaded through rotation, all runs reached full-aircraft **15 m** clearance, and all crosswind runs stayed in the centreline recovery band from the first climb sample. The largest clearance-distance change with finer steps was **0.00407 m**, within the **0.05 m** tolerance.

The offset reduced the lightest main-wheel load in every crosswind pair. With the static wake and wind from the left, it dropped from **0.0198 N** to **0.00362–0.00367 N**. The nose wheel was already unloaded there, and airflow supplied **22.363 N** against **22.372 N** of weight with the offset active. This moved the weakest wheel-load margin to the crosswind case and lowered the overall minimum. We kept the offset as a research result. All **36** targeted regression tests passed. **Problem 4 remains open.** [Wheel loads, force breakdown and clearance replays](trainer-350w-rotation-wheel-load-pitch.json)

### The 0.05° nose-up follow-up

The follow-up varied only the pitch target offset. It used the same **8.75–10.75 m/s** pitch ramp, **0.5 m/s** rudder start, **1.10 s** sideslip ramp and **11 m/s** rotation command. The full test covers both wakes in calm air and **0.10 m/s** crosswinds from each side, at ground/air steps of **0.50/2.50 ms** and **0.25/1.25 ms**.

The minimum across all runs rose from **0.00656 N** with no offset to **0.01256 N** with **+0.05°**, an increase of **92%**. The **+0.10°** offset had a minimum of **0.00362 N**. With **+0.05°**, the limiting case moved from calm air to wind from the left with the static wake. The finer step gave **0.01262 N** in that case.

| Condition | Advancing-flow wake, 0° → +0.05° | Static-air wake, 0° → +0.05° |
| --- | ---: | ---: |
| Calm air | 0.01679 → 0.02507 N | 0.00656 → 0.01496 N |
| Wind from the left | 0.04643 → 0.04055 N | 0.01981 → 0.01256 N |
| Wind from the right | 0.04751 → 0.03998 N | 0.03257 → 0.02499 N |

The table shows the lightest main wheel at the rotation command for the coarser step. The finer step reproduced the same pattern. The offset improved both calm-air cases and reduced the load in each crosswind case. Both main wheels stayed loaded through the command in all **12** full replays. Every run reached full-aircraft **15 m** clearance and all crosswind runs met centreline recovery. The largest difference in clearance distance between step sizes was **0.00457 m**, within the **0.05 m** tolerance. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.05° replay data](trainer-350w-pitch-offset-005.json)

### Comparing 0.04° and 0.05° nose-up

The **+0.04°** target offset gave a higher minimum main-wheel load than **+0.05°** at both step sizes. The coarser step gave a **0.00071 N** gain in the worst case across both wakes and all three wind conditions. The rudder start, sideslip ramp, pitch ramp speeds and rotation trigger match the archived **+0.05°** replays.

| Ground / air step | Minimum at +0.04° | Minimum at +0.05° | Gain |
| --- | ---: | ---: | ---: |
| 0.50 / 2.50 ms | 0.013274 N | 0.012565 N | 5.65% |
| 0.25 / 1.25 ms | 0.013290 N | 0.012624 N | 5.28% |

The smaller offset increased the minimum load in all crosswind pairs and reduced it in both calm-air pairs. The limiting case moved from the static wake with wind from the left to the static wake in calm air. All **12** full **+0.04°** replays passed wheel contact, full-aircraft **15 m** clearance and the applicable centreline checks. Clearance distances changed by at most **0.00130 m** between step sizes, inside the **0.05 m** tolerance. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.04° replays and matched comparison](trainer-350w-pitch-offset-004.json)

### Comparing all three small nose-up offsets

The comparison reruns all three offsets through rotation and liftoff in both wake models, in calm air and **0.10 m/s** wind from each side, at ground/air steps of **0.50/2.50 ms** and **0.25/1.25 ms**. The **0.5 m/s** rudder start, **1.10 s** sideslip ramp, **8.75–10.75 m/s** pitch ramp and **11 m/s** rotation trigger stay in place. The fresh **0.040°** and **0.050°** takeoff results matched the archived full-flight runs exactly through the takeoff handoff.

| Nose-up offset | Minimum at 0.50 / 2.50 ms | Minimum at 0.25 / 1.25 ms | Limiting case |
| --- | ---: | ---: | --- |
| +0.040° | 0.013274 N | 0.013290 N | Static wake, calm air |
| +0.045° | **0.013376 N** | **0.013440 N** | Static wake, wind from the left |
| +0.050° | 0.012565 N | 0.012624 N | Static wake, wind from the left |

**+0.045°** had the highest minimum at both step sizes. Its lead over **+0.040°** was **0.00010–0.00015 N** (**0.77–1.13%**). All **36** takeoff replays kept both main wheels loaded through the command. The **12** full **+0.045°** replays passed **15 m** full-aircraft clearance and the applicable centreline checks. The largest clearance-distance difference between step sizes was **0.00186 m**, within the **0.05 m** tolerance. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [Three-offset comparison and replay data](trainer-350w-pitch-offset-045.json)

### Comparing 0.043° and 0.045° nose-up

The **+0.043°** pitch target offset raised the minimum main-wheel load at rotation by about **0.00034 N**, or **2.5%**, at both step sizes. The static wake with **0.10 m/s** wind from the left set the minimum for both offsets. The comparison used all **12** new **+0.043°** runs and the archived **+0.045°** runs matched by wake, wind and step size.

| Ground / air step | Minimum at +0.043° | Minimum at +0.045° |
| --- | ---: | ---: |
| 0.50 / 2.50 ms | **0.013718 N** | 0.013376 N |
| 0.25 / 1.25 ms | **0.013781 N** | 0.013440 N |

Every **+0.043°** replay kept both main wheels loaded through rotation and passed full-aircraft **15 m** clearance. All eight crosswind replays met the centreline recovery check. Halving the steps changed clearance distance by at most **0.00149 m**, within the **0.05 m** tolerance. The **0.5 m/s** rudder start, **1.10 s** sideslip ramp and **11 m/s** rotation trigger stayed in place. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.043° replays and matched comparison](trainer-350w-pitch-offset-043.json)

### Comparing 0.0425° and 0.043° nose-up

The **+0.043°** pitch target offset kept the better minimum main-wheel load at both step sizes. Its lead was **0.16%** on the coarser step and **0.50%** on the finer step. The static-air wake set both minima, in calm air at **+0.0425°** and with **0.10 m/s** wind from the left at **+0.043°**.

| Ground / air step | Minimum at +0.0425° | Minimum at +0.043° |
| --- | ---: | ---: |
| 0.50 / 2.50 ms | 0.013696 N | **0.013718 N** |
| 0.25 / 1.25 ms | 0.013712 N | **0.013781 N** |

All **12** new replays kept both main wheels loaded through rotation and reached full-aircraft **15 m** clearance. All eight crosswind runs passed the centreline check. Clearance distance changed by at most **0.00133 m** when the steps were halved, within the **0.05 m** tolerance. The **0.5 m/s** rudder start, **1.10 s** sideslip ramp and **11 m/s** rotation trigger stayed in place. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.0425° replays and matched comparison](trainer-350w-pitch-offset-0425.json)

### Comparing 0.04275° and 0.043° nose-up

The ranking reversed with step size. **+0.04275°** led by **0.15%** on the coarser step and had the higher minimum across the full set. **+0.043°** led by **0.20%** on the finer step. Halving the steps changed the **+0.043°** minimum by **0.000063 N**, larger than either lead. The static-air wake set both minima, in calm air at **+0.04275°** and with **0.10 m/s** wind from the left at **+0.043°**.

| Ground / air step | Minimum at +0.04275° | Minimum at +0.043° |
| --- | ---: | ---: |
| 0.50 / 2.50 ms | **0.013738 N** | 0.013718 N |
| 0.25 / 1.25 ms | 0.013754 N | **0.013781 N** |

All **12** new replays kept both main wheels loaded through rotation and reached full-aircraft **15 m** clearance. All eight crosswind runs met the centreline check. The largest clearance-distance change between step sizes was **0.00101 m**, within the **0.05 m** tolerance. The **0.5 m/s** rudder start, **1.10 s** sideslip ramp and **11 m/s** rotation trigger stayed in place. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.04275° replays and matched comparison](trainer-350w-pitch-offset-04275.json)

### Third step size near 0.043° nose-up

The comparison tests **0.04275°**, **0.042875°** and **0.043°** across both wakes in calm air and with **0.10 m/s** wind from each side. The new step is **0.125 ms** on the ground, paired with **0.625 ms** in the air. All three offsets ran through rotation at the finest step. The intermediate **0.042875°** offset also ran at the existing step sizes. The rudder start, sideslip ramp, pitch ramp and **11 m/s** rotation trigger stayed in place.

| Ground / air step | Minimum at +0.04275° | Minimum at +0.042875° | Minimum at +0.043° |
| --- | ---: | ---: | ---: |
| 0.50 / 2.50 ms | 0.01373795 N | **0.01373869 N** | 0.01371758 N |
| 0.25 / 1.25 ms | 0.01375375 N | 0.01377483 N | **0.01378060 N** |
| 0.125 / 0.625 ms | 0.01375076 N | 0.01377184 N | **0.01377577 N** |

The two finer steps agreed on the complete ranking. At the finest step, **0.043°** led **0.042875°** by **0.00000393 N**, or **0.029%**. The last halving changed the **0.043°** minimum by **0.00000484 N**, slightly more than the lead. The static wake set all three finest-step minima, in calm air for **0.04275°** and **0.042875°**, and with wind from the left for **0.043°**.

Both main wheels stayed loaded through rotation in all **54** matched cases, including **18** new finest-step runs. The six finest-step **0.042875°** runs continued to **15 m** full-aircraft clearance and met the applicable centreline checks. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [Third-step comparison and replay data](trainer-350w-pitch-offset-third-step.json)

### Fourth step size for 0.042875° and 0.043°

We halved the ground step to **0.0625 ms** and reran both offsets in calm air and both **0.10 m/s** crosswinds with both wakes. The replays ended at established rotation. The paired **0.3125 ms** step applies to climb, after the wheel-load measurement. The **0.5 m/s** rudder start, **1.10 s** sideslip ramp, pitch ramp and **11 m/s** rotation trigger stayed in place.

| Ground step | Minimum at +0.042875° | Minimum at +0.043° |
| --- | ---: | ---: |
| 0.125 ms | 0.01377184 N | **0.01377577 N** |
| 0.0625 ms | 0.01377138 N | **0.01377190 N** |

**0.043°** remained first by **0.00000051 N** (**0.0037%**). Its minimum shifted by **0.00000387 N** between the two step sizes, and its lead narrowed from **0.00000393 N**. The static wake still set both minima, in calm air for **0.042875°** and with wind from the left for **0.043°**. All **12** runs kept both main wheels loaded through the command and established rotation. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [Fourth-step comparison and replay data](trainer-350w-pitch-offset-fourth-step.json)

### Halving the ground step to 0.03125 ms

The comparison uses both nose-up offsets, both wakes, and calm air and **0.10 m/s** wind from each side. The replays end at established rotation. The minimum load is measured at the **11 m/s** command, using the same **0.5 m/s** rudder start, **1.10 s** sideslip ramp, and **8.75–10.75 m/s** pitch ramp.

| Ground step | Minimum at +0.042875° | Minimum at +0.043° |
| --- | ---: | ---: |
| 0.0625 ms | 0.013771381 N | **0.013771895 N** |
| 0.03125 ms | 0.013771159 N | **0.013772220 N** |

**0.043°** still led, by **0.000001060 N** (**0.0077%**). The last halving changed the minimum by **−0.000000221 N** at **0.042875°** and **+0.000000324 N** at **0.043°**, both smaller than the lead. The limiting cases remained the static wake in calm air for **0.042875°** and the static wake with wind from the left for **0.043°**. All **12** new replays kept both mains loaded through the command and established rotation. All **36** targeted regression tests passed. **Problem 4 remains open** for trainer validation. [0.03125 ms comparison and replays](trainer-350w-pitch-offset-fifth-step.json)

### Warm-field check with the current takeoff setup

The current **0.043°** pitch offset was carried forward into the **27°C, 450 m** field case. The two wake models use the current higher-sag battery and refined propeller model, with **122.5 W** scheduled late in the ground roll. The runway is level. The atmospheric model gives **1.1146 kg/m³**, about **9%** below the standard-air replay. The test holds the **0.5 m/s** rudder start, **1.10 s** sideslip ramp and **11 m/s** rotation trigger fixed, and checks calm air and **0.10 m/s** wind from both sides at the established full-replay step sizes.

| Wind | Advancing-flow distance to 15 m | Static-air distance to 15 m |
| --- | ---: | ---: |
| Calm | 158.02 m | 158.10 m |
| From the left | 157.99 m | 158.06 m |
| From the right | 157.99 m | 158.04 m |

All **12** warm-field replays established rotation, kept both main wheels loaded through the command and passed full-aircraft **15 m** clearance. The distances were **2.85–6.29 m** longer than their matched standard-air runs. Halving the ground and air steps from **0.50/2.50 ms** to **0.25/1.25 ms** changed clearance distance by at most **0.00331 m**, within the **0.05 m** tolerance. The two standard-air controls reproduced their archived takeoff and clearance results exactly. All **36** targeted regression tests passed.

The lightest main wheel carried **0.859 N** at rotation in the warm field. In the calm static-wake run, the airflow supplied **20.51 N** upward at the command and the gear supplied **1.85 N**. In the matched standard-air run, airflow supplied **22.31 N** and the gear supplied **0.058 N**. The warmer, thinner air delayed clearance and left more weight on the wheels at the same rotation speed.

The **0.043°** offset is the working setting for this research configuration. **Problem 4 remains open** for validation of the installed wake, drivetrain and wheel loads on matching hardware. [Warm-field and standard-air replay comparison](trainer-350w-current-warm-field.json)

### Gust and runway-grade checks with the current setup

The **0.043°** setup uses the **0.5 m/s** rudder start, **1.10 s** sideslip ramp, **11 m/s** rotation trigger, and **122.5 W** late ground-roll schedule. Both wakes use **0.50/2.50 ms** and **0.25/1.25 ms** ground/air steps. The gust cases use the documented wind pulses, with the rotation headwind recentered so its peak coincides with the matching flat-calm rotation time. The grade cases use **0.5% downhill** and **0.5% uphill**, with the existing ideal brake hold for the uphill takeoff. These are separate standard-air tests.

| Test | Change in full-aircraft 15 m clearance distance from flat calm |
| --- | ---: |
| Side gust during ground roll | 0.006–0.057 m shorter |
| Headwind around rotation | 0.729–0.733 m shorter |
| Side gust during climb | Within 0.002 m |
| Updraft / downdraft during climb | About 0.27 m shorter / longer |
| 0.5% downhill | 0.412–0.504 m shorter |
| 0.5% uphill with brake hold | 0.466–0.553 m longer |

All **28** gust runs, **8** graded-runway runs, and **4** flat-calm controls passed. Both main wheels stayed loaded through the command, with the smallest load **0.0092 N** in the advancing-flow downhill case. Every accepted run passed full-aircraft **15 m** clearance and the gust runs met the centreline recovery check. The greatest clearance-distance change between step sizes was **0.00439 m**, within the **0.05 m** tolerance. The four flat-calm controls reproduced their archived rotation, wheel loads and clearance distances. All **39** targeted regression tests passed.

The modeled uphill brake held for **20 ms** and released at **5.4 W** in both wakes at both step sizes. All four unbraked uphill starts stopped on reverse propeller inflow, and all four deliberately oversized updrafts stopped at the supported angle-of-attack boundary. **Problem 4 remains open** for trainer validation. The current replays cover the tested gusts and slopes separately. [Current gust and runway-grade replays](trainer-350w-current-gust-grade.json)

## 4d What can be validated with measurements

The team has no trainer hardware. Published test data give component comparisons under the tested conditions. Measuring the installed propeller wake, tail forces and takeoff behaviour would require a matching trainer or test rig. For a future takeoff comparison, record the propeller, motor and battery, then capture wind, speed, wheel separation and climb alongside RPM, voltage and current. Keep separate runs for evaluating the fit.

The published UIUC Avistar example logs voltage, current, RPM and flight motion, using a 13 × 8 propeller on a different aircraft. It provides a reference for what to record. The open validation needs the same trainer's motor, speed controller, battery and propeller identified, with measured electrical input and shaft load across takeoff airspeeds, and an independent departure record containing wind, wheel separation and climb. [UIUC flight-test instrumentation](https://cs-people.bu.edu/rmancuso/files/papers/PropSysInst_SciTech22.pdf#page=8)

## Reproduce

The atmospheric and field work ran **62 targeted regression tests** covering the atmosphere, gusts, contact, propulsion, actuators, and obstacle geometry. The lower-RPM battery replay also ran all **237** AeroLab regression tests.

Run from the AeroLab root. The first two commands reuse the hash-checked aerodynamic tables from the trainer search. The component command reads the four source files listed in its benchmark report.

```powershell
node scripts/verify-trainer-gusts.mjs ../../work/trainer-span-search
node scripts/verify-trainer-runway.mjs ../../work/trainer-span-search
node scripts/benchmark-propeller-component.mjs ../../work/uiuc-apce-12x6 docs/propeller-component-benchmark.json
node scripts/benchmark-trainer-power-coverage.mjs ../../work/trainer-span-search ../../work/trainer-propwash-strength
node scripts/benchmark-trainer-high-rpm.mjs ../../work/trainer-span-search
node scripts/benchmark-trainer-installed-power.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-bench-power.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-forward-propeller.mjs ../../work/trainer-span-search ../../work/uiuc-apce-12x6 ../../work/apc-12x6-high-rpm/PER3_12x6E.dat
node scripts/diagnose-trainer-forward-wheel-separation.mjs ../../work/trainer-span-search
node scripts/verify-trainer-wing-wake-profile.mjs ../../work/trainer-span-search
node scripts/benchmark-trainer-inner-wing-wake.mjs ../../work/trainer-span-search ../../work/trainer-propwash-strength
node scripts/verify-trainer-inner-wing-wake-bounds.mjs ../../work/trainer-span-search
node scripts/verify-trainer-wing-wake-onset.mjs ../../work/trainer-span-search
node scripts/verify-trainer-wing-wake-clearance.mjs ../../work/trainer-span-search
node scripts/verify-trainer-main-wheel-load.mjs ../../work/trainer-span-search
node scripts/verify-trainer-main-wheel-clearance.mjs ../../work/trainer-span-search
node scripts/verify-trainer-main-wheel-crosswind.mjs ../../work/trainer-span-search
node scripts/audit-trainer-crosswind-climb-entry.mjs ../../work/trainer-span-search
node scripts/test-trainer-sideslip-blend.mjs ../../work/trainer-span-search
node scripts/test-trainer-early-rudder-steering.mjs ../../work/trainer-span-search
node scripts/test-trainer-rotation-wheel-load-pitch.mjs ../../work/trainer-span-search
node scripts/test-trainer-pitch-offset-005.mjs ../../work/trainer-span-search
node scripts/test-trainer-pitch-offset-004.mjs ../../work/trainer-span-search
node scripts/test-trainer-pitch-offset-045.mjs ../../work/trainer-span-search
node scripts/compare-trainer-pitch-offset.mjs ../../work/trainer-span-search 0.043 docs/trainer-350w-pitch-offset-045.json docs/trainer-350w-pitch-offset-043.json
node scripts/compare-trainer-pitch-offset.mjs ../../work/trainer-span-search 0.0425 docs/trainer-350w-pitch-offset-043.json docs/trainer-350w-pitch-offset-0425.json
node scripts/compare-trainer-pitch-offset.mjs ../../work/trainer-span-search 0.04275 docs/trainer-350w-pitch-offset-043.json docs/trainer-350w-pitch-offset-04275.json
node scripts/test-trainer-pitch-offset-third-step.mjs ../../work/trainer-span-search
node scripts/test-trainer-pitch-offset-fourth-step.mjs ../../work/trainer-span-search
node scripts/test-trainer-pitch-offset-fifth-step.mjs ../../work/trainer-span-search
node scripts/verify-trainer-current-warm-field.mjs ../../work/trainer-span-search
node scripts/verify-trainer-current-gust-grade.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-field.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-uphill-start.mjs ../../work/trainer-span-search
node scripts/verify-trainer-350w-warm-yaw.mjs ../../work/trainer-span-search
```
