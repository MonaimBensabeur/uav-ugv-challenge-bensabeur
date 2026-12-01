"""Pure-Python half of the ROS 2 node: converts already-parsed PX4 and UGV
messages into mission_fsm.Inputs, and FSM requests into vehicle-command
descriptions. No rclpy import, so it runs under pytest.

Command IDs and the offboard mode number are from px4_msgs VehicleCommand
(release/1.16) and PX4's ROS 2 offboard example.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple

from uav_ugv_tracker.mission_fsm import Inputs, Request
from uav_ugv_tracker.integration.frames import is_finite_vec, ned_to_enu
from uav_ugv_tracker.integration.freshness import Freshness

# MAVLink command IDs in px4_msgs/VehicleCommand
VEHICLE_CMD_DO_SET_MODE = 176
VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
VEHICLE_CMD_NAV_LAND = 21
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6          # param2 with DO_SET_MODE, param1 = 1


@dataclass
class VehicleSnapshot:
    """What the subscription callbacks store (already parsed)."""
    position_ned: Optional[Tuple[float, float, float]] = None
    xy_valid: bool = False
    z_valid: bool = False
    position_arrival: Optional[float] = None       # ROS clock, s
    armed: bool = False
    offboard: bool = False                          # nav_state == NAVIGATION_STATE_OFFBOARD (14)
    landed: bool = True


def build_inputs(now: float, snap: VehicleSnapshot, status: Freshness,
                 land: Freshness, goal: Optional[bool] = None) -> Inputs:
    uav = ned_to_enu(snap.position_ned) if is_finite_vec(snap.position_ned) else None
    return Inputs(
        now=now,
        uav=uav,
        armed=snap.armed,
        offboard=snap.offboard,
        landed=snap.landed,
        uav_stamp=snap.position_arrival,
        uav_valid=snap.xy_valid and snap.z_valid,
        status_valid=status.is_fresh(now) and land.is_fresh(now),
        ugv_goal_reached=goal,
    )


@dataclass
class CommandSpec:
    command: int
    param1: float = 0.0
    param2: float = 0.0


def requests_to_commands(requests: List[Request]) -> List[CommandSpec]:
    table = {
        Request.OFFBOARD: CommandSpec(VEHICLE_CMD_DO_SET_MODE, 1.0,
                                      float(PX4_CUSTOM_MAIN_MODE_OFFBOARD)),
        Request.ARM: CommandSpec(VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0),
        Request.LAND: CommandSpec(VEHICLE_CMD_NAV_LAND),
        Request.DISARM: CommandSpec(VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0),
    }
    return [table[r] for r in requests]      # order preserved: OFFBOARD before ARM


class RateLimiter:
    """At most one send per request type per `period` seconds."""

    def __init__(self, period: float = 1.0):
        self.period = period
        self.last = {}

    def allow(self, request: Request, now: float) -> bool:
        t = self.last.get(request)
        if t is None or now - t >= self.period:
            self.last[request] = now
            return True
        return False
