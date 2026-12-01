"""Final regression tests for five review findings (R1-R5). Each one was
reproduced against the previous code before the fix. Logic only.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from uav_ugv_tracker.integration.freshness import Freshness  # noqa: E402
from uav_ugv_tracker.mission_fsm import Inputs, MissionFSM, Params, Request, State  # noqa: E402
from test_mission_fsm import airborne_fsm, drive_east, fly, run, ugv_stopped_in_land  # noqa: E402


# R1: a measurement that arrives late must not count as fresh
def test_r1_late_arrival_is_not_fresh():
    f = Freshness(timeout=0.5)
    assert not f.accept(1.0, now=3.0)          # 2 s old on arrival
    assert not f.is_fresh(3.0)


def test_r1_ugv_pose_late_arrival_rejected():
    fsm = MissionFSM()
    assert not fsm.on_ugv_pose(1.0, 0.0, 0.0, now=2.5)


# R2: time spent waiting in SEARCH must not eat the mode/arm timeout
def test_r2_long_ground_wait_does_not_abort_takeoff():
    fsm = MissionFSM()
    for i in range(300):                         # 30 s on the ground, no UGV yet
        out = fsm.step(Inputs(i * 0.1, (0.0, 0.0, 0.0), armed=False, landed=True))
    assert out.state is State.SEARCH
    t = 30.0
    fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
    out = fsm.step(Inputs(t, (0.0, 0.0, 0.0), armed=False, landed=True))
    assert out.state is State.TAKEOFF and not fsm.aborted
    assert out.requests == [Request.OFFBOARD, Request.ARM]   # stream already warm


# R3: a withdrawn explicit goal before the LAND command returns to TRACK
def test_r3_goal_withdrawn_in_land_returns_to_track():
    fsm, t = ugv_stopped_in_land()
    fsm.on_ugv_pose(t, 6.0, 0.0, now=t)
    out = fsm.step(Inputs(t, (9.0, 0.0, 2.0), ugv_goal_reached=False, **fly()))
    assert out.state is State.TRACK


def test_r3_goal_still_true_keeps_landing_even_if_heuristic_disagrees():
    fsm, t = ugv_stopped_in_land()
    ax, ay = fsm._anchor
    fsm.on_ugv_pose(t, 6.0, 0.0, now=t)
    out = fsm.step(Inputs(t, (ax, ay, 2.0), ugv_goal_reached=True, **fly()))
    assert out.requests == [Request.LAND]


# R4: an aborted mission must not look like a successful DONE
def test_r4_abort_is_a_distinct_state():
    fsm = airborne_fsm(now=0.0)
    out, _, t = run(fsm, 0.1, 1.0, drive_east(1.0))
    out = fsm.step(Inputs(t, (1.0, 0.0, 5.0), armed=False, offboard=True, landed=False))
    assert out.state is State.ABORTED and out.state is not State.DONE
    assert fsm.abort_reason == "disarmed" and out.requests == []


def test_r4_emergency_landing_ends_aborted_not_done():
    fsm = airborne_fsm(Params(uav_pos_timeout=1.0))
    fsm.step(Inputs(0.5, (0.0, 0.0, 5.0), **fly()))
    fsm.step(Inputs(1.6, None, **fly()))
    out = fsm.step(Inputs(9.0, None, armed=False, landed=True))
    assert out.state is State.ABORTED


# R5: explicit heartbeat (stream) behaviour
def test_r5_brief_position_loss_keeps_heartbeat_with_last_setpoint():
    fsm = airborne_fsm(now=0.0)
    out, _, t = run(fsm, 0.1, 1.0, drive_east(1.0))
    last = out.setpoint
    out = fsm.step(Inputs(t + 0.3, None, **fly()))           # 0.3 s gap
    assert out.stream and out.setpoint == last and out.requests == []


def test_r5_committed_px4_landing_stops_the_stream():
    fsm, t = ugv_stopped_in_land()
    ax, ay = fsm._anchor
    fsm.on_ugv_pose(t, 6.0, 0.0, now=t)
    out = fsm.step(Inputs(t, (ax, ay, 2.0), **fly()))
    assert out.requests == [Request.LAND]
    assert not out.stream and out.setpoint is None


def test_r5_normal_flight_streams():
    fsm = airborne_fsm(now=0.0)
    out, _, _ = run(fsm, 0.1, 1.0, drive_east(1.0))
    assert out.stream and out.setpoint is not None
