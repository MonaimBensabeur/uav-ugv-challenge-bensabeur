"""Launch the tracker and, by default, the stand-in UGV.

    ros2 launch uav_ugv_tracker tracker.launch.py
    ros2 launch uav_ugv_tracker tracker.launch.py track_alt:=4.0 track_tolerance:=1.5
    ros2 launch uav_ugv_tracker tracker.launch.py with_ugv:=false   # a real UGV publishes /ugv/pose

PX4 SITL and the Micro XRCE-DDS agent must already be running (see README).
Tracker parameters match mission_fsm.Params names; the same defaults are in
config/tracker_params.yaml. The stand-in UGV's route, noise and dropouts are
in config/ugv_sim_params.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    "track_alt": "5.0",        # m, hover altitude while tracking
    "track_tolerance": "2.0",  # m, horizontal tracking tolerance
    "stale_timeout": "1.0",    # s, UGV pose older than this is stale
    "rate_hz": "10.0",         # control and heartbeat rate
    "stop_speed": "0.1",       # m/s, goal detection: UGV counts as stopped below this
    "stop_confirm": "2.0",     # s the stop must last
    "assist_alt": "2.0",       # m
    "assist_time": "5.0",      # s
    "land_distance": "1.0",    # m beside the UGV
    "land_max_dist": "1.5",    # m, landing pass radius
    "csv_path": "tracker_log.csv",
    "ugv_pose_topic": "/ugv/pose",
    "local_position_topic": "/fmu/out/vehicle_local_position",
    "vehicle_status_topic": "/fmu/out/vehicle_status_v1",   # PX4 < 1.16: /fmu/out/vehicle_status
    "land_detected_topic": "/fmu/out/vehicle_land_detected",
    "use_sim_time": "false",
}


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
    decl.append(DeclareLaunchArgument("with_ugv", default_value="true"))
    params = {k: LaunchConfiguration(k) for k in ARGS}
    tracker = Node(package="uav_ugv_tracker", executable="tracker_node",
                   name="uav_ugv_tracker", output="screen", parameters=[params])
    ugv_yaml = os.path.join(get_package_share_directory("uav_ugv_tracker"),
                            "config", "ugv_sim_params.yaml")
    ugv = Node(package="uav_ugv_tracker", executable="ugv_sim", name="ugv_sim",
               output="screen", condition=IfCondition(LaunchConfiguration("with_ugv")),
               parameters=[ugv_yaml, {"ugv_pose_topic": LaunchConfiguration("ugv_pose_topic"),
                                      "use_sim_time": LaunchConfiguration("use_sim_time")}])
    return LaunchDescription(decl + [ugv, tracker])
