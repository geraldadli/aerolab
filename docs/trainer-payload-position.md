# Problem 6 · Moving the payload on the SD7037 trainer

This first payload check uses the 2.15 m SD7037 trainer with its verified 1° wing mounting angle and 450 W takeoff setup. I modeled a secured **250 g package**, 100 × 60 × 60 mm, on the fuselage centerline at the original balance-point height. The three positions are 150 mm ahead of the unloaded balance point, at the balance point, and 150 mm behind it. The loaded aircraft weighs 24.82 N in the model. [SD7037 reference takeoff](trainer-sd7037-controlled-takeoff.md)

## Parked balance

| Load | Balance-point shift | Nose-wheel load | Load per main wheel | Pitch inertia |
| --- | ---: | ---: | ---: | ---: |
| Unloaded | 0 mm | 3.73 N | 9.32 N | 0.25144 kg·m² |
| Forward | 14.81 mm forward | 4.92 N | 9.95 N | 0.25679 kg·m² |
| Center | 0 mm | 4.14 N | 10.34 N | 0.25172 kg·m² |
| Aft | 14.81 mm aft | 3.35 N | 10.74 N | 0.25679 kg·m² |

Moving the package away from the balance point increases the aircraft's resistance to pitching. Forward and aft placements have the same pitch inertia in this symmetric example, but their nose-wheel loads differ by 1.57 N. At the same 11 m/s airflow and pose, moving the package forward also adds a nose-down aerodynamic moment about the loaded balance point. The verifier checks the full inertia tensor, parked force and moment balance, and the change of reference for aerodynamic torque.

The payload and bay positions are modeling assumptions. The package fits within the modeled fuselage outline. The study uses the existing gear spring and damping rates across all placements.

The model tracks the new balance point. The wheels, propeller, and clearance envelope stay in the same locations on the aircraft. Their distances from the balance point change. The aerodynamic calculation uses the airflow at the original reference point and applies the resulting forces and turning moments about the new balance point. Runway distances use the same point on the airframe in every case.

## Calm-air takeoff

All three payload positions passed the existing controlled rotation and sustained liftoff checks at both ground step sizes, 0.50 and 0.25 ms. The controller used the verified SD7037 settings and the same **11 m/s rotation trigger**.

| Load | Lightest main wheel at rotation | Liftoff distance |
| --- | ---: | ---: |
| Unloaded | 1.53 N | 12.35 m |
| Forward | 2.45 N | 14.16 m |
| Center | 2.57 N | 13.92 m |
| Aft | 2.71 N | 13.69 m |

The aft package left the runway 0.47 m sooner than the forward package. All loaded positions used more runway than the unloaded reference. At the precision shown, both step sizes give the same liftoff distances.

## Whole-aircraft 15 m clearance

All four configurations passed sustained climb, the finite obstacle and 15 m clearance in calm air at both step sizes. The step pairs were 0.50 / 2.50 ms and 0.25 / 1.25 ms for ground and air.

| Load | Distance to 15 m | Energy to 15 m | Minimum obstacle margin |
| --- | ---: | ---: | ---: |
| Unloaded | 154.30 m | 0.53322 Wh | 1.068 m |
| Forward | 161.13 m | 0.58998 Wh | 0.359 m |
| Center | 160.37 m | 0.58962 Wh | 0.429 m |
| Aft | 159.76 m | 0.58949 Wh | 0.497 m |

The aft placement reached 15 m about 1.37 m sooner than the forward placement among these three loaded cases. The greatest clearance-distance change between steps for a loaded case was 0.0000039 m, within the existing **0.05 m** tolerance. These results cover three centerline positions in calm air. [Mass properties and replay data](trainer-payload-position.json)

## Crosswinds

I repeated the same three 250 g payload positions in a steady **0.10 m/s** wind from each side, using both ground and air step pairs. The wind was present from the start of the ground roll through climb. All 12 runs passed the checks for controlled rotation, sustained climb, centerline recovery, the finite obstacle, and whole-aircraft 15 m clearance. The **11 m/s** rotation trigger stayed in use. The largest clearance-distance change between step pairs was **0.000006 m**, within the **0.05 m** tolerance.

| Load | Liftoff in either wind | Distance to 15 m in either wind | Smallest obstacle margin |
| --- | ---: | ---: | ---: |
| Forward | 14.15 m | 161.13 m | 0.358 m |
| Center | 13.92 m | 160.52 m | 0.428 m |
| Aft | 13.69 m | 159.76 m | 0.496 m |

The wind directions and step sizes give the same distances at the table's precision. In both winds the aft placement lifted off about **0.47 m** sooner than forward and reached 15 m about **1.37 m** sooner. It reached 15 m **0.76 m** sooner than center. In the left crosswind the aft placement drifted up to **10.0 cm** from the centerline during climb, compared with **8.9 cm** for center and **8.3 cm** for forward. All three met the existing path limits. [Crosswind replay data and comparisons](trainer-payload-crosswinds.json)

## Sideways shifts at the aft station

I kept the 250 g package 150 mm aft of the unloaded balance point and tested it on the centerline and 30 mm left and right. The package remains inside the modeled fuselage outline at each station. The solver balances both roll and pitch on the parked gear and uses the same point on the aircraft to measure all runway distances.

| Aft payload position | Sideways balance-point shift | Parked left main | Parked right main |
| --- | ---: | ---: | ---: |
| 30 mm left | 2.96 mm left | 10.91 N | 10.57 N |
| Centerline | 0 mm | 10.74 N | 10.74 N |
| 30 mm right | 2.96 mm right | 10.57 N | 10.91 N |

The parked nose wheel carried 3.35 N in all three cases. The modeled wing, installed controller, and gear rates were the same for each position.

### Flight comparison

All 18 runs passed controlled rotation and reached whole-aircraft 15 m clearance. The positions lifted off at about **13.69 m**, and clearance distances ranged from **159.755 to 159.761 m**. The largest clearance-distance difference between time steps was **0.0000098 m**, within the **0.05 m** tolerance. The **11 m/s** rotation trigger stayed in use.

| Aft payload position | Peak climb drift in calm air | Wind from right | Wind from left |
| --- | ---: | ---: | ---: |
| 30 mm left | 22.1 cm | 14.9 cm | 30.4 cm |
| Centerline | 3.0 cm | 3.6 cm | 10.0 cm |
| 30 mm right | 15.7 cm | 22.7 cm | 8.8 cm |

Drift is the largest sideways distance from the runway centerline during climb, measured at the same point on the airframe. The left offset in the left crosswind took **6.45 s** to settle back into the path band at both time steps, exceeding the **6.00 s** deadline. That was the only rejection, giving **16 passes out of 18 runs**. The centerline placement had the lowest worst-case drift of the three. Its liftoff, clearance, energy and obstacle results reproduced the previous centerline data exactly. [Sideways-offset replay data](trainer-payload-lateral-offsets.json)

## How far left can the aft payload move?

I swept ten left offsets from 20 to 28 mm for the 250 g payload at the same 150 mm aft station. Each offset ran in calm air and in steady 0.10 m/s crosswinds from either side, using both ground/air step pairs (0.50/2.50 ms and 0.25/1.25 ms). A pass required the airplane to return within 10 cm of the centerline and slow its sideways motion to within 0.05 m/s by 6 s after climb entry. It then had to hold both limits for at least 2 s and stay inside them through the rest of the 15 s run.

| Left offset | Calm recovery | Wind from right | Wind from left | Passes all six runs |
| --- | ---: | ---: | ---: | --- |
| 20.0 mm | 3.32 s | 2.30 s | 5.30 s | Yes |
| 24.0 mm | 3.51 s | 2.92 s | 5.95 s | Yes |
| 24.1 mm | 3.51 s | 2.93 s | 5.97 s | Yes |
| 24.2 mm | 3.52 s | 2.94 s | 5.98 s | Yes |
| 24.3 mm | 3.52 s | 2.95 s | 5.98 s | Yes |
| **24.4 mm** | **3.53 s** | **2.96 s** | **6.00 s** | **Yes** |
| 24.5 mm | 3.53 s | 2.97 s | 6.01 s | No |

Both time-step pairs gave the same recovery times at the precision shown. **24.4 mm was the farthest passing offset tested**, with zero timing margin in the wind from the left. The study verifier counts the 6.00 s sample as on time despite floating-point clock roundoff. At 24.5 mm the left-crosswind case settled one 10 ms sample later and missed the deadline at both step sizes. The 24.75, 25, and 28 mm cases also missed the deadline in that wind.

All 60 test runs passed controlled takeoff with the **11 m/s** rotation trigger, cleared the finite obstacle, and reached whole-aircraft **15 m clearance**. The largest clearance-distance change between time steps was **0.000015 m**, within the **0.05 m** tolerance. The offset bound applies to the simulated trainer and these wind conditions. [Left-offset replay data](trainer-payload-left-offset-limit.json)

## How far right can the aft payload move?

I kept the 250 g payload 150 mm aft of the unloaded balance point and ran the centerline plus 14 right offsets. The wind conditions, two solver step pairs and six-second recovery criteria were the same as in the left-offset sweep. The modeled outline fits the 60 mm wide package up to 45 mm from centerline. The fit check rejected 45.1 mm.

| Right offset | Calm recovery | Wind from right | Wind from left | Passes all six runs |
| --- | ---: | ---: | ---: | --- |
| Centerline | 0.01 s | 0.01 s | 2.84 s | Yes |
| 24.4 mm | 3.12 s | 3.58 s | 0.01 s | Yes |
| 30.0 mm | 3.45 s | 3.80 s | 0.01 s | Yes |
| 36.0 mm | 3.73 s | 5.97 s | 3.19 s | Yes |
| **36.1 mm** | **3.73 s** | **5.99 s** | **3.19 s** | **Yes** |
| 36.2 mm | 3.74 s | 6.01 s | 3.20 s | No |
| 45.0 mm | 4.07 s | 6.61 s | 3.72 s | No |

Both step pairs gave the same times at the precision shown in the table. At 33 mm the right-crosswind recovery took 5.31 s with the standard step and 5.39 s with the half step. Both passed. The farthest passing offsets tested were **24.4 mm left** and **36.1 mm right**. The wind from the right left just 0.01 s of timing margin at 36.1 mm. These offsets describe the modeled package and tested small, steady winds.

All 90 runs passed controlled takeoff with the **11 m/s** rotation trigger, cleared the finite obstacle and achieved whole-aircraft **15 m clearance**. The largest clearance-distance change between time steps was **0.000032 m**, within the **0.05 m** tolerance. Twelve runs missed the recovery deadline, all with wind from the right. [Right-offset replay data](trainer-payload-right-offset-limit.json)

## Reproduce

Start from the [verified 1° wing data](trainer-sd7037-controlled-takeoff.md). Run from the AeroLab root.

```powershell
$trial = '../../work/trainer-sd7037-incidence-1deg'
node scripts/verify-trainer-payload.mjs $trial "$trial/payload-static.json" static
node scripts/verify-trainer-payload.mjs $trial "$trial/payload-takeoff.json" takeoff
node scripts/verify-trainer-payload.mjs $trial "$trial/payload-clearance.json" clearance
foreach ($placement in 'forward','center','aft') {
  node scripts/verify-trainer-payload.mjs $trial "$trial/payload-$placement-right.json" clearance $placement '-0.1'
  node scripts/verify-trainer-payload.mjs $trial "$trial/payload-$placement-left.json" clearance $placement '0.1'
}
foreach ($placement in 'aft-left','aft','aft-right') {
  node scripts/verify-trainer-payload.mjs $trial "$trial/lateral-$placement-calm.json" clearance $placement '0'
  node scripts/verify-trainer-payload.mjs $trial "$trial/lateral-$placement-right-wind.json" clearance $placement '-0.1'
  node scripts/verify-trainer-payload.mjs $trial "$trial/lateral-$placement-left-wind.json" clearance $placement '0.1'
}
foreach ($offset in '20','24','24.1','24.2','24.3','24.4','24.5','24.75','25','28') {
  foreach ($wind in '0','-0.1','0.1') {
    node scripts/verify-trainer-payload.mjs $trial "$trial/payload-left-$offset-wind-$wind.json" clearance "aft-left-$offset" $wind
  }
}
$rightStations = @('aft-centerline') + ('24.4','30','32','33','34','35','36','36.1','36.2','36.3','36.4','37','37.5','45' |
  ForEach-Object { "aft-right-$_" })
foreach ($placement in $rightStations) {
  foreach ($wind in '0','-0.1','0.1') {
    node scripts/verify-trainer-payload.mjs $trial "$trial/payload-right-study-$placement-wind-$wind.json" clearance $placement $wind
  }
}
node scripts/verify-trainer-payload.mjs $trial "$trial/payload-fit-right-45.json" static aft-right-45
```
