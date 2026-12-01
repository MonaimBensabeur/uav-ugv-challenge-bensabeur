# Task C: debugging

## Status of the planted-bug file

The brief says the starter repository holds a broken copy of the tracker
with three or four planted bugs. That copy was not published. The challenge
repository (`alfaisalx-center/uav-ugv-tracking-challenge`, commit `482a419`)
has an empty `starter/` folder, and its README lists the Task C buggy copy
as "not yet added".

I have not invented a broken file to debug. This report has two parts:

- **Part 1:** three real defects I found and fixed in my own tracker while
  integrating it with PX4 v1.16.
- **Part 2:** for each bug class the brief names, the symptom, how I would
  confirm it, and the guard and test in this tracker.

If the buggy copy is published, I will debug it with the same method and add
it here.

## Part 1: defects found in my own integration

I found all three by checking my prepared code against PX4's published
interface: `dds_topics.yaml`, the message definitions and the ROS 2 user
guide for release 1.16. None was observed in a simulator run, because I had
no simulator when I found them.

### 1. Vehicle status topic name (PX4 v1.16 message versioning)

- **Defect:** `interface_config.py` subscribed to `/fmu/out/vehicle_status`.
- **Root cause:** from v1.16, PX4 versions its bridged messages.
  `VehicleStatus.msg` has `MESSAGE_VERSION = 1`, so the bridge publishes it
  as `/fmu/out/vehicle_status_v1`. `VehicleLocalPosition` and
  `VehicleCommand` are version 0 and keep their plain names.
- **Expected symptom:**
  - No status messages arrive, so the node's status check never passes.
  - The FSM treats the vehicle state as unknown. It repeats its last output
    for 1 s, then stops sending setpoints and requests nothing.
  - The UAV never arms and stays on the ground. The CSV stays in SEARCH and
    `/fmu/in/offboard_control_mode` goes silent.
- **Fix:** the default is now `/fmu/out/vehicle_status_v1`. Every PX4 topic
  name is also a node parameter (`vehicle_status_topic:=...`), so older PX4
  releases need only a launch argument.
- **Confirmation so far:**
  - `check_package.py` confirms the launch arguments, YAML and node
    parameters agree.
  - The stub wiring test confirms the node subscribes to whatever the
    parameter says.
- **Still to confirm in simulation:** `ros2 topic list | grep vehicle_status`
  and `ros2 topic echo --once` on that topic.

### 2. QoS durability on PX4 subscriptions

- **Defect:** the subscriptions to `/fmu/out/*` used `BEST_EFFORT` with
  `TRANSIENT_LOCAL` durability.
- **Root cause:**
  - PX4's user guide says subscribers must use the sensor-data profile:
    best effort, volatile, keep last 5.
  - A `TRANSIENT_LOCAL` subscriber does not match a `VOLATILE` publisher.
  - DDS reports this as an incompatible-QoS event, not an error, so the
    callback simply never fires.
- **Expected symptom:** the same silent loss of position, status and land
  detector data as defect 1. `ros2 topic hz` shows the topic is publishing,
  but the node receives nothing.
- **Fix:** `PX4_OUT_QOS` is now best effort, volatile, depth 5. Publishers
  to `/fmu/in/*` keep the ROS defaults, which PX4 accepts.
- **Still to confirm in simulation:** `ros2 topic info -v
  /fmu/out/vehicle_local_position` lists both endpoints with compatible
  QoS, and the CSV shows `uav_valid = 1`.

### 3. `use_sim_time` defaulted to true

- **Defect:** the launch file set `use_sim_time:=true`.
- **Root cause:** with sim time on, a node's clock only advances when
  something publishes `/clock`. The standard `make px4_sitl gz_x500` setup
  does not bridge Gazebo's clock to ROS 2.
- **Expected symptom:**
  - The node clock stays at zero, so the 10 Hz timer never fires.
  - There is no heartbeat, so PX4 refuses offboard.
  - Every UGV pose looks stale or future-dated.
- **Fix:** the default is now `false`. All nodes then use the same wall
  clock, and the uXRCE-DDS bridge synchronises PX4 time.
- **Still to confirm in simulation:** the CSV time column advances at
  10 rows per second.

## Part 1b: confirmed in PX4 v1.16.2 SITL (30 November 2026)

| Defect | Evidence from the SITL runs |
|---|---|
| 1. Status topic name | `ros2 topic list` shows `/fmu/out/vehicle_status_v1`; `ros2 topic echo --once` returned `arming_state`, `nav_state`, `pre_flight_checks_pass: true` (`results/history/rev6_main/ros_px4_link_check.txt`). The UAV armed and entered OFFBOARD. |
| 2. QoS durability | `uav_valid = 1` in every CSV row of every run; `/fmu/out/vehicle_local_position` received at ≈100 Hz. |
| 3. `use_sim_time` | CSV time advances at 10 rows per second; `/fmu/in/offboard_control_mode` measured at 9.998 Hz. |

### 4. Offboard loss on the first SITL run (environment)

- **Symptom:** the first run reached TRACK, then ended `ABORTED`,
  `offboard lost`.
- **Evidence:** PX4's flight log has `offboard_control_signal_lost` with the
  battery at 52% and no battery warning. The PX4 console shows "time jump
  detected", and the UAV position jumped 2 m in one 0.1 s tick. Logs are in
  `results/history/rev6_attempt1_aborted/`.
- **Cause:** the Gazebo clock stalled under WSL2, and PX4's 1 s offboard-loss
  timeout expired.
- **Fix (simulation only):** `COM_OF_LOSS_T 3`. Six later runs reached DONE.
  On hardware I would keep 1 s.

### 5. PX4 status freshness windows shorter than PX4's publish periods (found in SITL evidence, fixed)

- **Defect (revision 6):** `tracker_node.py` judged `vehicle_status_v1`
  and `vehicle_land_detected` stale after 0.5 s.
- **What the bags showed:** PX4 publishes them at about 2 Hz and about 1 Hz
  (intervals of 0.50 s and 1.00 s, up to 1.36 s under load). Replaying the
  recorded arrival times through the same rule marks 45-46% of control
  ticks as "status invalid".
- **Effect:** while status is invalid, the FSM makes no transitions and
  repeats its last setpoint. After 1 s it withholds the setpoint, which
  stops the offboard stream.
  - In run D the longest invalid streak reached 1.0 s. That delayed
    HOLD → TRACK by 1.0 s, and the peak was 3.92 m.
  - This probably contributed to the first-run abort (defect 4). The CSV
    is written every tick even when the stream is withheld, so its
    continuity does not prove the heartbeat continued.
- **Fix (commit after tag `baseline-rev6-verified`):**
  - `Freshness(timeout=1.5)` for status (3 × 0.5 s) and
    `Freshness(timeout=2.5)` for the land detector (2.5 × 1.0 s).
  - Two node-level tests in `test_adapter_wiring_stub.py`:
    - the heartbeat and transitions survive PX4's rates with a 1.6 s
      land-detector gap. This test fails on the old 0.5 s code.
    - the stream is still withheld when the land detector goes silent for
      5 s.
- **Stale-data protection is unchanged:**
  - The UGV pose limits are untouched: stale after 1 s, plus the stamp,
    order and future checks.
  - The UAV position limit is untouched: stale after 1 s at about 100 Hz,
    and airborne loss → PX4 LAND.
  - Freshness is still judged on the ROS arrival clock, because PX4
    timestamps are on PX4's clock.
  - Only the two low-rate PX4 status topics got windows matched to their
    publish rates.
  - Cost: detecting a silent status link after it stops now takes up to
    1.5 s / 2.5 s instead of 0.5 s. A dead PX4 link is still caught within
    1 s through the position check.
- **Confirmation:**
  - 105 tests pass plus 2 strict expected failures; 36/36 mutants caught.
  - Two new SITL runs (E, F): 0% paused ticks (the same arrivals under the
    old rule: 44-46%).
  - Both dropout recoveries 0.00 s in both runs.
  - Mean 0.84-0.89 m, max 2.76-2.77 m, 93.8-94.7% of TRACK within 2 m.
  - DONE, disarmed, scorer 6/6 PASS.
  - Watch item: touchdown 1.32-1.33 m against 1.17-1.27 m before. This
    arises in PX4's descent after the handover; see the README.
  - Comparison table: `results/history/BEFORE_AFTER.md`.

## Part 2: the brief's bug classes and how this tracker handles them

| Bug class (brief) | Expected symptom | How to confirm | Guard in this tracker | Test |
|---|---|---|---|---|
| NED/ENU frame mismatch between UGV and UAV poses | UAV flies to the mirrored point: x and y swapped. Distance grows as the UGV moves; heads north when the UGV drives east | Drive the UGV east only; echo `/ugv/pose` and `/fmu/in/trajectory_setpoint`. The setpoint's NED x must be about 0 and y must grow | All FSM maths is ENU. `frames.enu_to_ned` / `ned_to_enu` are used only at the PX4 boundary, in the node and in `build_inputs` | `test_integration_utils.py` (round trips, axis checks); `test_adapter_wiring_stub.py` (UGV at ENU (2, 1) → setpoint NED (1, 2, -5)) |
| Altitude sign error | UAV commanded to z = +5 in NED, which is 5 m underground. It stays on the ground or descends, and never reaches TRACK | `ros2 topic echo /fmu/in/trajectory_setpoint`: z must be about -5 while tracking | Altitudes are positive ENU in `Params`; `enu_to_ned` negates z once | `test_integration_utils.py`; wiring stub asserts z = -5.0 |
| Stale pose used without a timestamp check | UAV keeps flying to an old UGV position through a dropout; no HOLD in the CSV | Stop the UGV publisher, or set `dropouts:=[...]`. The CSV must show TRACK → HOLD within about 1 s | `UgvEstimate.offer` rejects non-finite, duplicate, out-of-order, future and already-stale stamps; `is_fresh` is judged on the stamp, not on arrival | `test_rev4_hardening.py`, `test_final_regressions.py`; mutation check (stale, late and NaN mutants caught) |
| QoS mismatch between publisher and subscriber | Callback never fires, with no error. Looks like a dead topic | `ros2 topic info -v <topic>` on both ends; `ros2 topic hz` from the CLI works while the node gets nothing | PX4 QoS set as the PX4 guide requires (defect 2). The UGV pose is best effort on both sides | Part 1, defect 2 |

## Method I would use on the published buggy copy

1. Run it once in the same scenario as my tracker. Keep its CSV and log.
2. Check in a fixed order: topic exists, QoS, frame, altitude sign, clock,
   heartbeat rate, command order, state transitions.
3. For each bug: show the line, explain the cause, apply the smallest fix,
   and rerun. Confirm the CSV metric changed for that reason alone.
4. One bug per commit. Add a unit test where the bug can be reproduced
   without the simulator.
