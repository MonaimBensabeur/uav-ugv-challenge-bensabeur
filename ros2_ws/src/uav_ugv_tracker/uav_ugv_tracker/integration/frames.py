"""Frame, time and distance helpers for the PX4 / ROS 2 boundary.

ENU (ROS, REP-103): x east, y north, z up.
NED (PX4):          x north, y east, z down.
Both are right-handed, so converting a position is a swap of x and y plus a
sign flip on z. The same function converts in both directions.

The UGV pose (/ugv/pose) is ENU in PX4's local frame: same origin as
VehicleLocalPosition (the UAV position when EKF2 started), axes rotated.
"""

import math
from typing import Optional, Tuple

from uav_ugv_tracker.mission_fsm import horizontal_distance

Vec3 = Tuple[float, float, float]


def enu_to_ned(p: Vec3) -> Vec3:
    x_e, y_n, z_u = p
    return (y_n, x_e, -z_u)


def ned_to_enu(p: Vec3) -> Vec3:
    x_n, y_e, z_d = p
    return (y_e, x_n, -z_d)


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_enu_to_ned(yaw_enu: float) -> float:
    """ENU yaw is measured from east, counter-clockwise; NED yaw from north,
    clockwise. yaw_ned = pi/2 - yaw_enu."""
    return wrap_pi(math.pi / 2 - yaw_enu)


def yaw_ned_to_enu(yaw_ned: float) -> float:
    return wrap_pi(math.pi / 2 - yaw_ned)


def horizontal_error(uav_enu: Vec3, ugv_enu: Tuple[float, float]) -> float:
    """Tracking error as the brief defines it: horizontal UAV-to-UGV
    distance. Same function the FSM uses."""
    return horizontal_distance(uav_enu[:2], ugv_enu)


def ros_time_to_sec(sec: int, nanosec: int) -> float:
    """builtin_interfaces/Time -> float seconds, on whichever clock the
    message was stamped with (sim time under use_sim_time:=true)."""
    return float(sec) + float(nanosec) * 1e-9


def px4_us_to_sec(timestamp_us: int) -> float:
    """PX4 uORB `timestamp` is microseconds on PX4's own clock. It is NOT the
    ROS clock. The node therefore uses the ROS arrival time as the FSM's
    uav_stamp and keeps this value for gap and order checks only."""
    return timestamp_us * 1e-6


def is_finite_vec(v: Optional[Vec3]) -> bool:
    return v is not None and all(isinstance(c, (int, float)) and math.isfinite(c) for c in v)
