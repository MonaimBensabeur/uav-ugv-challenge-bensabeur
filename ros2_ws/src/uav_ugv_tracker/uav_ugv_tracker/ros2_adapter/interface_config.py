"""Every ROS 2 / PX4 interface detail the node depends on lives here.

Target setup (the challenge repository ships no starter code, so these
come from PX4's own published interface):

- PX4 v1.16, uXRCE-DDS bridge, px4_msgs branch release/1.16.
- ROS 2 Humble (Ubuntu 22.04) or Jazzy (Ubuntu 24.04).
- Gazebo Harmonic, `make px4_sitl gz_x500`.

Sources:
- Topic names: `src/modules/uxrce_dds_client/dds_topics.yaml` (release/1.16).
- Versioned messages: `msg/versioned/*.msg`. VehicleStatus has
  MESSAGE_VERSION = 1, so its topic gets the `_v1` suffix.
  VehicleLocalPosition and VehicleCommand are version 0 and have no suffix.
- QoS: the PX4 ROS 2 user guide. Subscribers to PX4 topics must use the
  sensor-data profile; publishers can keep the ROS defaults.

The PX4 topic names are also node parameters, so a different PX4 release
needs only a launch argument. Run `ros2 topic list | grep fmu` to check.
"""

# ---- PX4 topics (defaults for PX4 v1.16) ------------------------------------
TOPIC_LOCAL_POSITION = "/fmu/out/vehicle_local_position"
TOPIC_VEHICLE_STATUS = "/fmu/out/vehicle_status_v1"     # "/fmu/out/vehicle_status" before v1.16
TOPIC_LAND_DETECTED = "/fmu/out/vehicle_land_detected"
TOPIC_OFFBOARD_MODE = "/fmu/in/offboard_control_mode"
TOPIC_TRAJECTORY = "/fmu/in/trajectory_setpoint"
TOPIC_COMMAND = "/fmu/in/vehicle_command"

# ---- UGV interface (defined by this project; see ugv_sim_node) ---------------
# geometry_msgs/PoseStamped, ENU metres in the PX4 local frame (origin = the
# UAV's position when EKF2 started, i.e. its spawn point), header.stamp =
# measurement time on the ROS clock.
TOPIC_UGV_POSE = "/ugv/pose"
UGV_GOAL_TOPIC = None      # no goal signal: the FSM detects the goal stop itself

# ---- PX4 enums (msg/versioned/VehicleStatus.msg, release/1.16) ---------------
NAV_STATE_OFFBOARD = 14
ARMING_STATE_ARMED = 2

# ---- QoS ---------------------------------------------------------------------
# PX4 -> ROS: sensor-data profile (best effort, volatile, keep last 5). A
# RELIABLE or TRANSIENT_LOCAL subscriber does not match PX4's publishers and
# receives nothing, silently.
PX4_OUT_QOS = dict(reliability="best_effort", durability="volatile", depth=5)
# ROS -> PX4: ROS defaults are compatible with PX4's subscribers.
PX4_IN_QOS = dict(reliability="reliable", durability="volatile", depth=10)
# UGV pose: best effort on both sides, like a real GPS stream.
UGV_QOS = dict(reliability="best_effort", durability="volatile", depth=10)

# PX4 target for VehicleCommand (SITL instance 0)
TARGET_SYSTEM = 1
TARGET_COMPONENT = 1


def make_qos(spec):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(
        reliability=(ReliabilityPolicy.BEST_EFFORT if spec["reliability"] == "best_effort"
                     else ReliabilityPolicy.RELIABLE),
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if spec["durability"] == "transient_local"
                    else DurabilityPolicy.VOLATILE),
        history=HistoryPolicy.KEEP_LAST, depth=spec["depth"])


def ugv_message_type():
    from geometry_msgs.msg import PoseStamped
    return PoseStamped


def ugv_xy_stamp(msg):
    """Return (stamp_seconds, x_enu, y_enu) from a UGV PoseStamped."""
    st = msg.header.stamp
    return st.sec + st.nanosec * 1e-9, msg.pose.position.x, msg.pose.position.y


def px4_timestamp_us(node):
    """PX4 message timestamp in microseconds, as in PX4's offboard example.
    The uXRCE-DDS bridge handles the time sync with PX4."""
    return int(node.get_clock().now().nanoseconds / 1000)
