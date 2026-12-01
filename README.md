# UAV-UGV Tracking Challenge: Abdelmounaim Bensabeur

A PX4 quadrotor in SITL finds a ground robot (UGV), tracks it from 5 m
within 2 m horizontally, and holds during pose dropouts. It assists the UGV
at its goal, then lands beside it and disarms. The tracker is a ROS 2
(`rclpy`) package.

| Task | Where |
|---|---|
| A: UAV design | `docs/uav_design.md` (and `.pdf`) |
| B: tracker | `ros2_ws/src/uav_ugv_tracker/` |
| C: debugging | `docs/debugging.md` |
| Evaluation log and recording | `results/` |

## A note on the starter code

The challenge repository (commit `482a419`) has an empty `starter/` folder.
Its README lists the Docker image, SITL launch, tracker stub and Task C
buggy copy as "not yet added". So this submission targets PX4's own
published interface and brings what the starter would have provided:

- **PX4 interface:** PX4 v1.16 with the uXRCE-DDS bridge, `px4_msgs`
  `release/1.16`, Gazebo Harmonic `gz_x500`, and ROS 2 Humble or Jazzy.
  Topic names, message versions and QoS follow PX4's `dds_topics.yaml`,
  message definitions and ROS 2 user guide.
- **A stand-in UGV** (`ugv_sim`): drives a waypoint route and publishes a
  noisy pose with scheduled dropouts on `/ugv/pose`, as the brief describes.
  It is kinematic only; nothing is spawned in Gazebo.
- **A scorer** (`evaluate_log`) for the brief's four measures, run on the
  tracker's CSV. It is not the official harness, and its thresholds are my
  assumptions.

## How it works

```
/ugv/pose (PoseStamped, ENU) ─┐
/fmu/out/vehicle_local_position ─┤   tracker_node (10 Hz timer)
/fmu/out/vehicle_status_v1 ─────┼─► callbacks copy data ─► MissionFSM.step() ─► heartbeat + setpoint
/fmu/out/vehicle_land_detected ─┘                                      └─► OFFBOARD / ARM / LAND / DISARM
                                                                       └─► CSV row
```

- **All decisions are in `mission_fsm.py`.** It is pure Python and tested
  without ROS. The node only moves data and converts frames at the PX4
  boundary (ENU ↔ NED). PX4's position controller flies to the setpoint.
- **States:** SEARCH → TAKEOFF → TRACK → ASSIST → LAND → DONE. HOLD is
  entered from TRACK when the UGV pose is older than 1 s. ABORTED covers
  disarm or offboard loss, position loss and timeouts.

| State | Behaviour |
|---|---|
| SEARCH | On the ground: waits for a fresh UGV pose. In the air: expanding square around the last known UGV position |
| TAKEOFF | Streams setpoints for 1 s, requests OFFBOARD, then ARM, and climbs to 5 m |
| TRACK | Setpoint = smoothed UGV position at 5 m |
| HOLD | Pose stale (> 1 s): hold a fixed point. Fresh pose → TRACK; 3 s without one → SEARCH |
| ASSIST | UGV moved more than 2 m and then stopped (< 0.1 m/s for 2 s): hover 2 m over it for 5 s |
| LAND | Fly to 1 m on the UGV's right, check 0.7-1.5 m on fresh data, request PX4 LAND, then DISARM once landed |
| DONE | Landed and disarmed |

**Pose checks.** Each UGV pose must be finite, newer than the last, not
from the future, and not already stale on arrival. Freshness is judged on
the message stamp, not on arrival time.

**Heartbeat.** `OffboardControlMode` and `TrajectorySetpoint` go out every
tick at 10 Hz. PX4 needs more than 2 Hz. The callbacks never block.

## Run it

Supported combinations, per PX4's ROS 2 guide: Ubuntu 22.04 + ROS 2 Humble, or
Ubuntu 24.04 + ROS 2 Jazzy. Full step-by-step commands, with
troubleshooting, are in `docs/LOCAL_RUN.md`. In short:

```bash
# terminal 1: DDS agent
MicroXRCEAgent udp4 -p 8888
# terminal 2: PX4 SITL + Gazebo (from PX4-Autopilot, release/1.16)
make px4_sitl gz_x500
# terminal 3: tracker + stand-in UGV
cd ros2_ws && colcon build && source install/setup.bash
ros2 launch uav_ugv_tracker tracker.launch.py csv_path:=$PWD/../results/tracker_log.csv
# afterwards: score the log
ros2 run uav_ugv_tracker evaluate_log ../results/tracker_log.csv
```

## Parameters

| Launch argument | Default | Meaning |
|---|---|---|
| `track_alt` | 5.0 m | tracking altitude |
| `track_tolerance` | 2.0 m | horizontal tolerance |
| `stale_timeout` | 1.0 s | UGV pose age limit |
| `rate_hz` | 10 Hz | control and heartbeat rate |
| `stop_speed`, `stop_confirm` | 0.1 m/s, 2 s | goal detection |
| `assist_alt`, `assist_time` | 2 m, 5 s | assist hover |
| `land_distance`, `land_max_dist` | 1.0 m, 1.5 m | landing offset and pass radius |
| `csv_path` | `tracker_log.csv` | log file |
| `*_topic` | PX4 v1.16 names | e.g. `vehicle_status_topic:=/fmu/out/vehicle_status` for PX4 < 1.16 |
| `with_ugv` | true | start the stand-in UGV |

The stand-in UGV's route, speed, noise, dropouts and pose delay are in
`config/ugv_sim_params.yaml`. Each can be overridden, for example
`ros2 run uav_ugv_tracker ugv_sim --ros-args -p dropouts:="[30.0, 3.0]"`.

## Tests (no simulator needed)

```bash
cd ros2_ws/src/uav_ugv_tracker
python3 -m pytest -q          # 105 pass + 2 strict expected failures (see limitations)
python3 mutation_check.py     # plants 36 bugs in mission_fsm.py; the tests catch all 36
python3 smoke_mission.py out  # point-mass closed loop, writes a CSV and a summary
python3 check_package.py      # package.xml, setup.py, launch, YAML and node parameters agree
```

The tests cover:
- the state machine, pose checks, frames and command order;
- the CSV logger and the scorer;
- the stand-in UGV model;
- a closed-loop run of the default scenario through the real FSM, with a
  point-mass UAV;
- the node's wiring, with ROS replaced by stubs.

None of these is a PX4 or Gazebo run.

## Results

| Check | Result |
|---|---|
| Unit tests, mutation check, package check | Pass: 105 tests + 2 strict expected failures; 36/36 mutants; 0 package problems (`results/test_logs/`) |
| Point-mass closed loop (logic only) | DONE; acquisition 2.6 s; mean TRACK error 0.18 m (max 1.46 m); landed 0.97 m from the UGV |
| PX4 SITL + Gazebo, final code, main run E (v1.16.2, Gazebo Harmonic 8.15, ROS 2 Humble, WSL2) | DONE at 70.2 s; acquisition 13.3 s; mean TRACK error 0.89 m (max 2.77 m, 394/420 ticks within 2 m); both dropouts recovered (0.0 s, 0.0 s); ASSIST reached; landed and disarmed, final distance 1.42 m (1.32 m to the UGV's route-model position at touchdown). Scorer: 6/6 PASS |
| Second run with the final code (run F) | DONE; mean 0.84 m, max 2.76 m; recoveries 0.0 s; final distance 1.35 m. Scorer: 6/6 PASS (`results/run_f/`) |
| Six earlier runs with revision 6 code | All DONE, 6/6 PASS (`results/history/`) |
| Screen recording (≤ 2 min, main run E) | `docs/recording.mp4` |

All eight completed SITL runs passed this local evaluation, but in every
run the tracking distance briefly exceeded 2 m after a dropout (peaks
2.76-3.92 m), because HOLD keeps a fixed point while the UGV drives on.
A recovery of "0.0 s" means the tracker returned to TRACK on the same
logged 10 Hz tick on which the UGV pose became fresh again. It does not
mean the UAV was instantly back within the 2 m tolerance. The earlier
aborted attempt (below) is not one of the eight.

The PX4 runs need one simulator setting under WSL2: `COM_OF_LOSS_T 3`
(PX4's offboard-loss timeout; the default is 1 s). On the first attempt
with revision 6, a Gazebo clock stall made PX4 see the heartbeat as lost,
and the UAV left OFFBOARD 21 s into TRACK. The tracker correctly reported
`ABORTED: offboard lost`. The logs are in
`results/history/rev6_attempt1_aborted/`.

The recorded runs then showed a tracker weakness: the PX4 status freshness
windows (0.5 s) were shorter than PX4's publish periods. This was fixed
after integration (1.5 s / 2.5 s, with node tests). It was the only code
change after revision 6. See `docs/debugging.md`, defects 4 and 5, and the
before/after comparison in `results/history/BEFORE_AFTER.md`.

## Known limitations

- **Strict 2 m reading.** Two cases exceed 2 m. They are kept as strict
  expected failures in the tests:
  - a dropout during which the UGV moves more than about 2.1 m, because
    HOLD stays in place as the brief requires;
  - a takeoff 2.3 m or more from the UGV.

  The brief scores the mean error during TRACK, which both cases pass.
- **Goal detection is a heuristic** (moved, then stopped for 2 s). A long
  stop mid-route (around 8 s) would trigger ASSIST. The FSM returns to
  TRACK if the UGV drives off before the landing is committed.
- **A committed landing is not interrupted** by a UGV dropout. PX4 owns
  the descent.
- **The UGV is not rendered in Gazebo.** It exists as a pose stream.
- **The CSV distance is measured to the tracker's filtered UGV estimate**
  (what the UAV knows), not to ground truth. An official harness with
  ground truth would score against the true UGV position.
- **Landing distance.** With the final code, touchdown was 1.32-1.33 m
  from the UGV's route-model position (1.17-1.27 m with revision 6). The
  tracker handed over to PX4 LAND at 0.86-0.89 m, inside revision 6's
  0.80-1.24 m range, so the difference arises in PX4's descent. With two
  runs this is a watch item, not an established effect. After landing, the
  logged distance moves with pose noise: 8-14% of DONE rows exceed 1.5 m
  (0-4% before). The scorer reads the last row.
- **Task A is an analytical design.** No hardware was built or tested.

## One design decision I would change with more time

During a dropout the UAV holds a fixed point, because the brief says never
to act on an old pose. With more time I would predict the UGV forward from
its last estimated velocity for a bounded time (about 1-2 s) and cap the
UAV's speed. That would keep the error under 2 m for typical GPS dropouts.
It would also make the "pose delayed by 300 ms" case better: compensate
for the measured delay instead of only rejecting stale data.

## AI use

This submission was produced with substantial AI assistance (Claude,
Anthropic). In detail:

- **Design and code (revisions 1-6):** AI assistance was used for
  research, the Task A calculations and report drafting, the tracker code,
  the tests and the documentation. I set the requirements and targets,
  made or approved the design decisions, and directed each revision.
- **Integration and evidence (final phase):** an AI agent working in my
  environment, under my instructions, did the following:
  - installed and configured PX4 v1.16 SITL, Gazebo, `px4_msgs` and the
    DDS agent;
  - ran the tests and the SITL missions;
  - diagnosed the integration problems in `docs/debugging.md` from the
    logs;
  - applied the one approved post-integration fix (defect 5);
  - captured the recording and prepared the results documentation.
- **Results:** every result in this repository comes from actual runs
  whose logs are included. None was written by hand.

I am responsible for this submission. I am preparing to explain and adapt
the design, the code and the results in the Stage 3 review.
