# uav_ugv_tracker

ROS 2 (ament_python) package: the UAV tracker for the UAV-UGV challenge,
plus a stand-in UGV and a CSV scorer. The architecture, parameters and
limitations are in the repository README. The full run procedure is in
`docs/LOCAL_RUN.md`.

| Executable | What it does |
|---|---|
| `tracker_node` | The tracker: PX4 offboard control driven by `mission_fsm.py` |
| `ugv_sim` | Stand-in UGV: waypoint route, noisy `/ugv/pose`, scheduled dropouts |
| `evaluate_log` | Scores a tracker CSV against the brief's four measures |

## Layout

```
uav_ugv_tracker/
  mission_fsm.py            all mission decisions (pure Python)
  integration/              frames, freshness, PX4 message <-> FSM contract, CSV logger
  ros2_adapter/             interface_config.py (topics, QoS, enums), tracker_node.py
  sim/                      ugv_route.py (pure Python model), ugv_sim_node.py
  evaluation.py             CSV scorer
launch/tracker.launch.py    tracker + stand-in UGV
config/                     tracker_params.yaml, ugv_sim_params.yaml
test/                       unit, regression, wiring (stubbed ROS), closed-loop tests
```

## Build and run

```bash
cd ros2_ws
colcon build --packages-select uav_ugv_tracker   # px4_msgs must already be built or in src/
source install/setup.bash
ros2 launch uav_ugv_tracker tracker.launch.py
```

## Tests (no ROS, no simulator)

Run from this folder:

```bash
python3 -m pytest -q        # 103 pass + 2 strict expected failures
python3 mutation_check.py   # 36/36 planted bugs caught
python3 smoke_mission.py out
python3 strict_envelope.py
python3 check_package.py    # metadata, entry points, launch, YAML, node parameters
```
