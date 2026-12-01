"""Tests for the repository-independent integration helpers (no ROS)."""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_ugv_tracker.integration.adapter_contract import (  # noqa: E402
    RateLimiter, VehicleSnapshot, build_inputs, requests_to_commands,
    VEHICLE_CMD_COMPONENT_ARM_DISARM, VEHICLE_CMD_DO_SET_MODE,
)
from uav_ugv_tracker.integration.frames import (  # noqa: E402
    enu_to_ned, horizontal_error, ned_to_enu, px4_us_to_sec, ros_time_to_sec,
    yaw_enu_to_ned, yaw_ned_to_enu,
)
from uav_ugv_tracker.integration.freshness import Freshness  # noqa: E402
from uav_ugv_tracker.mission_fsm import Request  # noqa: E402


def test_enu_ned_round_trip_and_axes():
    assert enu_to_ned((1.0, 2.0, 5.0)) == (2.0, 1.0, -5.0)   # east 1, north 2, up 5
    assert ned_to_enu(enu_to_ned((3.0, -4.0, 2.5))) == (3.0, -4.0, 2.5)


def test_yaw_conversion():
    assert math.isclose(yaw_enu_to_ned(0.0), math.pi / 2)        # facing east
    assert math.isclose(yaw_enu_to_ned(math.pi / 2), 0.0, abs_tol=1e-12)  # facing north
    for y in (-3.0, -1.0, 0.3, 2.9):
        assert math.isclose(yaw_ned_to_enu(yaw_enu_to_ned(y)), y, abs_tol=1e-12)


def test_horizontal_error_ignores_altitude():
    assert horizontal_error((3.0, 4.0, 5.0), (0.0, 0.0)) == 5.0


def test_time_conversions():
    assert ros_time_to_sec(12, 500_000_000) == 12.5
    assert px4_us_to_sec(2_000_000) == 2.0


def test_freshness_rejects_bad_stamps_and_repeats():
    f = Freshness(timeout=0.5)
    assert f.accept(1.0, now=1.0)
    assert not f.accept(1.0, now=1.1)            # repeated message
    assert not f.accept(0.9, now=1.1)            # out of order
    assert not f.accept(float("nan"), now=1.1)
    assert not f.accept(9.0, now=1.1)            # far future
    assert f.is_fresh(1.4) and not f.is_fresh(1.6)


def test_build_inputs_converts_and_flags_validity():
    status, land = Freshness(0.5), Freshness(0.5)
    status.accept(10.0, 10.0)
    land.accept(10.0, 10.0)
    snap = VehicleSnapshot(position_ned=(2.0, 1.0, -5.0), xy_valid=True, z_valid=True,
                           position_arrival=10.0, armed=True, offboard=True, landed=False)
    inp = build_inputs(10.1, snap, status, land)
    assert inp.uav == (1.0, 2.0, 5.0) and inp.uav_valid and inp.status_valid
    snap.z_valid = False
    assert not build_inputs(10.1, snap, status, land).uav_valid
    assert not build_inputs(11.0, snap, status, land).status_valid        # status stale
    snap.position_ned = (float("nan"), 0.0, 0.0)
    assert build_inputs(10.1, snap, status, land).uav is None


def test_requests_map_in_order():
    cmds = requests_to_commands([Request.OFFBOARD, Request.ARM])
    assert [c.command for c in cmds] == [VEHICLE_CMD_DO_SET_MODE, VEHICLE_CMD_COMPONENT_ARM_DISARM]
    assert cmds[1].param1 == 1.0
    assert requests_to_commands([Request.DISARM])[0].param1 == 0.0


def test_rate_limiter():
    rl = RateLimiter(1.0)
    assert rl.allow(Request.ARM, 0.0)
    assert not rl.allow(Request.ARM, 0.5)
    assert rl.allow(Request.OFFBOARD, 0.5)
    assert rl.allow(Request.ARM, 1.0)
