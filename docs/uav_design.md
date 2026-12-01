# Task A: Quadrotor design for the UAV-UGV tracking mission

Abdelmounaim Bensabeur

## 1. Requirements and targets

A PX4 quadrotor carries a 150 g downward camera and an onboard ROS 2 tracker for 20 min, including 3 min of hover-and-track. My targets, at standard air: land with 20% of minimum rated energy; thrust-to-weight ratio (T/W) of at least 2.0 on a full pack and 1.4 at end-of-mission voltage; and no published rating exceeded at 100% throttle within its stated time basis, so no T/W figure relies on a limit the vehicle does not enforce.

## 2. Selected configuration

| Part | Choice | Reason |
|------------|-------------------------------------|---------------------------------|
| Frame | Holybro X500 V2, 500 mm, 610 g | PX4 airframe 4019 geometry |
| Motors | T-Motor MN3508 KV580, 103 g | 18 A for 180 s; bench data on 12x4 |
| Props | T-Motor P12x4 carbon, 14.5 g | Rated 4 kg |
| ESCs | T-Motor AIR 20A, 21 g | 20 A continuous, 30 A for 10 s |
| Adapters | 4 x 6061 plate, 38 x 38 x 3 mm | Motor Ø25 PCD to frame 16 x 16 mm |
| Avionics | Pixhawk 6C, M10 GPS, SiK, PM02 V3 | PX4 native |
| Companion | Raspberry Pi 5, own BEC | Tracker on TELEM2 |
| Battery | Tattu 4S 10000 mAh 25C LiPo, 940 g | 148 Wh minimum |
| Power path | XT60; PDB-to-motor leads soldered | No rated element exceeded |

**Mass budget.** All-up weight **2645 g**: frame 610, propulsion 554, adapter plates 56, avionics 140, companion 100, camera and mount 170, PDB and wiring 75, battery 940 g (256 g allowances).

## 3. Thrust-to-weight ratio and electrical limits

**T/W.** Each motor hovers at 661 g, 69% command and 5450 rpm, in the prop's optimum band. Full-throttle thrust scales with V²: 1050 g at 14.8 V becomes 1353 g at 16.8 V. T/W is **2.05** on a full pack, 1.59 at nominal (14.8 V) and **1.50** at the end of the mission (14.4 V, an assumed 3.6 V/cell under load). It reaches 1.4 at 3.47 V/cell. At 40 °C and 600 m, T/W falls to 1.75 / 1.36 / 1.29, **below both targets**; they hold at standard air only.

**Ratings at 100% on a full pack.** Each prop makes 1353 g (rated 4 kg); each motor draws 12.4 A (motor 18 A for 180 s, ESC 20 A continuous). The 50.4 A total is under the XT60s' 60 A, but only for 1 minute, and **nothing on the vehicle enforces that duration**: it is a residual risk, not a protection. The worst steady state the position controller allows (25° tilt plus 1 m/s climb, end voltage) draws 27.5 A (29.4 A hot) against 30 A continuous. That bound is **conditional** on those two PX4 limits and does not hold in manual modes.

**Not verified, so not called compliant.** Five items have no continuous rating or no confirmed part: the Tattu pack (25C is per cell), its leads, the PDB's on-board XT60, the motor leads and the motor itself (only a 180 s rating). A props-off load test of the battery-to-PDB path (30 A for 20 min, rise under 30 K) gives evidence for this build, not a rating; the motor items need a supervised test outside this assessment.

**Protection.** No fuse in the discharge path: one that opens in flight stops all four motors. Protection is conductor sizing, PM02 monitoring with the PX4 battery failsafe and a current-limited first power-up.

## 4. Endurance

**Hover power.** Bench power is measured at the supply, so ESC and motor losses are included. Power-law interpolation between 600 g at 62.2 W and 770 g at 90.3 W gives P = 62.2 x (661/600)^1.50 = **71.9 W per motor**. Avionics budget: 13.3 W nominal (Pi 5 about 7 W, camera, FC, GPS, radio, 88% converters), 22.4 W conservative; I use **15 W**. Hover needs 302.5 W (20.4 A).

**Mission energy.** Each phase applies a factor to propulsion power: climb 0.5 min x 1.20 (3.0 Wh), search and track 16 min x 1.10 (88.3 Wh), hover-and-track 3 min x 1.05 (15.8 Wh), landing 0.5 min x 0.90 (2.3 Wh), so the load needs **109.5 Wh**.

**Pack and endurance.** I assume 17 mΩ for the pack (3 mΩ per cell plus leads). At the 22.2 A average it loses 2.5%, so the cells supply **112.3 Wh**. Of 148 Wh minimum (14.8 V x 10.0 Ah), 80% is usable: **118.4 Wh**. After the mission **24%** is left; endurance to the 20% reserve is **21.1 min**. Avionics at 10 / 20 / 25 W give 21.4 / 20.8 / 20.4 min.

**Sensitivity**, one change at a time (endurance; charge left after 20 min): +100 g, 20.0 min, 20%; +200 g, 18.9 min, 16%; +10% mass or +10% power, 19.2 min, 17%; hot day, 19.5 min, 18%; 12.5% less pack energy, 18.4 min, 13%. Every single case finishes the mission, but six land **at or below the 20% reserve**. +100 g takes full-pack T/W to 1.97; +200 g takes end T/W to 1.398; +200 g and +10% power take the sustained bound over 30 A. Stacked adverse cases do not finish (15.1-15.6 min).

**Cross-checks.** Momentum theory gives a plausible 0.54 hover efficiency; for the stock kit the method gives 17.8 min at 85% pack use against Holybro's "~18 minutes hover" (consistent, not validation).

## 5. Alternatives

**Stock X500 V2 propulsion with a 4S3P Li-ion pack** (20.8 min) is rejected: at 100% its prop makes 1469 g (rated 1.2 kg), its motor draws 18.0 A (17 A for 180 s) and 73.1 A passes three 60 A XT60s. An 85% PWM cap leaves end T/W at 1.17. Stock propulsion on LiPo gives 12.0-17.7 min; this design on Li-ion ends at T/W 1.21-1.36.

## 6. Assembly and pre-flight checklist (props off for steps 1-7)

1. **Mechanical.** Plates on the motor bases (flush M3 heads), motors in PX4 Quad X order: M1 front-right CCW, M2 rear-left CCW, M3 front-left CW, M4 rear-right CW. Pixhawk centred, arrow forward; GPS mast away from power leads; top-plate corners clear. Battery strapped twice on an anti-slip pad; camera underneath with a clear view.
2. **Wiring, battery disconnected, in this order.** ESC power leads soldered to the bare PDB; motor leads to the ESCs, temporarily joined until step 6 confirms direction; XT60 on the Tattu leads; PM02 V3 between battery and PDB, its cable to POWER1; ESC signals to outputs 1-4 in motor order; last, GPS, SiK radio (TELEM1), receiver (RC IN) and Pi (TELEM2, own BEC).
3. **Polarity and continuity.** Multimeter: no short across the battery connector, correct polarity at the PDB and each ESC. First power-up through a current limiter.
4. **PX4 setup.** Airframe 4019. Calibrate sensors, level horizon and the PM02 against a meter. Battery: 4 cells, 10000 mAh (minimum rating; 9000 would return before 20 min), empty 3.5 V/cell; failsafe low 25%, critical 20% (return), emergency 10% (land). Tilt limit 25°, climb 1 m/s, PWM 400 Hz. Set offboard-loss and RC-loss actions and a geofence.
5. **ESC calibration (PWM).** QGroundControl Power: start calibration with props off, USB connected and battery unplugged; plug the battery in when prompted, wait for the tones.
6. **Props-off bench test.** Motor test for each motor's position and direction (swap two leads to reverse one), then solder and insulate the motor leads. Arm and disarm. Trigger RC-loss, telemetry-loss and offboard-loss failsafes and the kill switch. Check the ROS 2 link with `uxrce_dds_client status`.
7. **Centre of gravity.** Slide the battery until the frame balances front-to-back at the centre plate; balance sideways by placement.
8. **Before any authorised flight** (none here). Cells 4.15-4.20 V, within 0.05 V; props, straps and camera secure; GPS and EKF healthy.
