# Running the mission locally

Target: Ubuntu 22.04 + ROS 2 Humble, or Ubuntu 24.04 + ROS 2 Jazzy, on
native Linux. Under WSL2, Gazebo needs a GUI (WSLg); otherwise run headless
(step 4).

Paths below assume:
- PX4 is in `~/PX4-Autopilot`;
- this repository is cloned to `~/uav-ugv`.

## 1. ROS 2

Install ROS 2 Humble (22.04) or Jazzy (24.04) from docs.ros.org, desktop
variant. Then:

```bash
sudo apt install -y python3-colcon-common-extensions python3-pytest
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc    # jazzy on 24.04
```

## 2. PX4 v1.16 + Gazebo

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive -b release/1.16
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh      # installs the toolchain and Gazebo; reboot afterwards
cd ~/PX4-Autopilot && make px4_sitl gz_x500       # first build takes a while; Ctrl+C once Gazebo is up
```

## 3. ROS 2 workspace: px4_msgs, the DDS agent, this package

```bash
cd ~/uav-ugv/ros2_ws/src
git clone https://github.com/PX4/px4_msgs.git -b release/1.16                  # must match PX4
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git -b v2.4.2       # Humble; v2.4.3 for Jazzy
cd ~/uav-ugv/ros2_ws
colcon build                # px4_msgs takes several minutes the first time
source install/setup.bash
ros2 pkg executables uav_ugv_tracker     # expect: evaluate_log, tracker_node, ugv_sim
```

Before anything flies, run the unit tests:

```bash
cd ~/uav-ugv/ros2_ws/src/uav_ugv_tracker && python3 -m pytest -q && python3 check_package.py
```

## 4. Run the mission (three terminals)

Source `~/uav-ugv/ros2_ws/install/setup.bash` in every terminal.

```bash
# T1: DDS agent
MicroXRCEAgent udp4 -p 8888

# T2: PX4 SITL + Gazebo (add HEADLESS=1 in front to skip the Gazebo window)
cd ~/PX4-Autopilot && make px4_sitl gz_x500
#   in the pxh> shell, once, if no QGroundControl is connected:
#   param set NAV_DLL_ACT 0
#   param set COM_RCL_EXCEPT 4
#   under WSL2 also: param set COM_OF_LOSS_T 3   (Gazebo clock stalls can exceed the 1 s default)

# T3: tracker + stand-in UGV
mkdir -p ~/uav-ugv/results
ros2 launch uav_ugv_tracker tracker.launch.py csv_path:=$HOME/uav-ugv/results/tracker_log.csv
```

The default scenario runs as follows:
1. The UGV waits 20 s, then drives a 30 m route.
2. Its pose drops out twice, at 32 s for 2 s and at 44 s for 1.5 s.
3. It stops at the goal at about 50 s.
4. In the point-mass test the mission reaches DONE at 64 s. Expect PX4 to
   take somewhat longer, because its climb and landing are slower.

## 5. Check and score

While it runs (T4):

```bash
ros2 topic list | grep -E "fmu|ugv"
ros2 topic hz /fmu/in/offboard_control_mode     # about 10 Hz
ros2 topic echo /fmu/in/trajectory_setpoint --once   # z about -5 while tracking
```

Afterwards:

```bash
ros2 run uav_ugv_tracker evaluate_log ~/uav-ugv/results/tracker_log.csv | tee ~/uav-ugv/results/evaluation.txt
```

## 6. Troubleshooting, in this order

| Symptom | Check | Likely fix |
|---|---|---|
| No `/fmu/...` topics | Is the agent running? Does PX4 print `uxrce_dds_client ... synchronized`? | Start T1 before T2; same port 8888 |
| `/fmu/out/vehicle_status_v1` missing but `/fmu/out/vehicle_status` exists | PX4 older than 1.16 | Add `vehicle_status_topic:=/fmu/out/vehicle_status` to the launch command (and use the matching `px4_msgs` branch) |
| Topics exist but the CSV shows `uav_valid` 0 and the state stays SEARCH | `ros2 topic info -v /fmu/out/vehicle_local_position`: QoS of both ends | Subscriptions must be best effort and volatile (already set in `interface_config.py`) |
| Node prints nothing / CSV time does not advance | `use_sim_time` | Keep `use_sim_time:=false` unless `/clock` is bridged |
| PX4 refuses to arm: GCS or RC not available | pxh> output | Start QGroundControl, or set `NAV_DLL_ACT 0` and `COM_RCL_EXCEPT 4`. If manual control is still required, check `COM_RC_IN_MODE` in the PX4 parameter reference for 1.16 |
| Arm accepted, then immediately leaves offboard | `ros2 topic hz /fmu/in/offboard_control_mode` | Must be above 2 Hz; check the node is not blocked |
| UAV flies to the wrong place | Echo `/ugv/pose` and `/fmu/in/trajectory_setpoint` | Setpoint NED = (UGV y, UGV x, -5). The UGV must be in PX4's local frame (origin = UAV spawn) |
| Ends ABORTED | `abort_reason` column in the CSV | The reason names the cause (disarmed, offboard lost, position lost, mode or arm not confirmed) |
| Message type errors on `px4_msgs` | `px4_msgs` branch | Rebuild `px4_msgs` from the branch that matches the PX4 firmware |

## 7. Recording (2 minutes maximum)

Screen-record Gazebo next to a terminal running the launch (state changes
are logged). Then show the `evaluate_log` output. A good order is:

1. takeoff;
2. tracking;
3. dropout → HOLD → TRACK;
4. ASSIST;
5. landing;
6. scorer output.
