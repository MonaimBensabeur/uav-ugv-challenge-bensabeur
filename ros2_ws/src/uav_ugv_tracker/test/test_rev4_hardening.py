"""Revision 4 regression tests: each test reproduces a defect or pins a
contract raised in the independent review (B1-B6). Logic only: no ROS, no
PX4, no simulator.

Run from ros2_ws/src/uav_ugv_tracker/:  python -m pytest -q
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from uav_ugv_tracker.mission_fsm import Inputs, MissionFSM, Params, Request, State  # noqa: E402
from test_mission_fsm import (  # noqa: E402
    AT_5M, airborne_fsm, drive_east, fly, run, ugv_stopped_in_land,
)


def finite_setpoint(out):
    return out.setpoint is None or all(math.isfinite(v) for v in out.setpoint)


# ---- B1: stale UGV data must not authorise a landing -----------------------

def test_b1_stale_ugv_before_descent_does_not_authorise_landing():
    """Defect (rev 3): in LAND, before the LAND request, the safety check
    used the last smoothed UGV position even when it was stale."""
    fsm, t = ugv_stopped_in_land()
    ax, ay = fsm._anchor
    # No more UGV poses. The UAV is still 1 m off the spot while the data
    # goes stale, then arrives on the spot.
    for _ in range(15):
        out = fsm.step(Inputs(t, (ax + 1.0, ay, 2.0), **fly()))
        t = round(t + 0.1, 6)
    for _ in range(15):
        out = fsm.step(Inputs(t, (ax, ay, 2.0), **fly()))
        t = round(t + 0.1, 6)
        assert Request.LAND not in out.requests
    assert out.state is State.HOLD


def test_b1_hold_after_stale_in_land_is_a_fixed_point():
    fsm, t = ugv_stopped_in_land()
    p0 = (7.2, -1.1, 2.0)                                # off the spot: no landing yet
    outs = []
    for _ in range(25):
        outs.append(fsm.step(Inputs(t, p0, **fly())))
        t = round(t + 0.1, 6)
    held = [o.setpoint for o in outs if o.state is State.HOLD]
    assert held and all(sp == held[0] for sp in held)


def test_b1_committed_landing_is_not_interrupted_by_ugv_dropout():
    """Contract: once LAND has been requested, PX4 owns the descent. A UGV
    dropout does not interrupt it (interrupting a descent is not
    automatically safer, and the spot was checked on fresh data)."""
    fsm, t = ugv_stopped_in_land()
    ax, ay = fsm._anchor
    out = fsm.step(Inputs(t, (ax, ay, 2.0), **fly()))
    assert out.requests == [Request.LAND]
    for _ in range(30):                                  # UGV silent from here
        t = round(t + 0.1, 6)
        out = fsm.step(Inputs(t, (ax, ay, 1.0), armed=True, offboard=False, landed=False))
    assert out.state is State.LAND and out.requests == [Request.LAND]


# ---- B2: invalid measurements ----------------------------------------------

@pytest.mark.parametrize("stamp,x,y", [
    (float("nan"), 1.0, 1.0),
    (1.0, float("nan"), 1.0),
    (1.0, 1.0, float("inf")),
    (float("inf"), 1.0, 1.0),
    (-float("inf"), 1.0, 1.0),
])
def test_b2_non_finite_ugv_pose_is_rejected(stamp, x, y):
    """Defect (rev 3): NaN/inf passed the stamp checks (every comparison with
    NaN is False) and produced NaN setpoints."""
    fsm = airborne_fsm(now=0.0)
    assert fsm.on_ugv_pose(stamp, x, y, now=1.0) is False
    out = fsm.step(Inputs(1.0, (0.0, 0.0, 5.0), **fly()))
    assert finite_setpoint(out)


def test_b2_out_of_order_and_future_rejected():
    fsm = airborne_fsm(now=0.0)
    assert fsm.on_ugv_pose(0.5, 1.0, 0.0, now=0.5)
    assert not fsm.on_ugv_pose(0.4, 9.0, 9.0, now=0.6)     # older than last
    assert not fsm.on_ugv_pose(0.5, 9.0, 9.0, now=0.6)     # duplicate
    assert not fsm.on_ugv_pose(5.0, 9.0, 9.0, now=0.7)     # far future
    assert fsm.ugv.raw == (1.0, 0.0)


def test_b2_non_finite_uav_position_never_reaches_a_setpoint():
    fsm = airborne_fsm(now=0.0)
    fsm.on_ugv_pose(0.1, 0.0, 0.0, now=0.1)
    out = fsm.step(Inputs(0.1, (float("nan"), 0.0, 5.0), **fly()))
    assert finite_setpoint(out)


def test_b2_non_finite_now_produces_no_setpoint_or_request():
    fsm = airborne_fsm(now=0.0)
    out = fsm.step(Inputs(float("nan"), (0.0, 0.0, 5.0), **fly()))
    assert out.setpoint is None and out.requests == []


# ---- B3: offboard and arming status ----------------------------------------

def _to_takeoff():
    fsm = MissionFSM()
    fsm.on_ugv_pose(0.0, 0.0, 0.0, now=0.0)
    fsm.step(Inputs(0.0, (0.0, 0.0, 0.0), armed=False, landed=True))
    return fsm


def test_b3_no_blind_rearm_after_disarm_during_takeoff():
    """Defect (rev 3): TAKEOFF re-requested ARM after PX4 disarmed it."""
    fsm = _to_takeoff()
    t = 0.0
    for _ in range(15):                                   # warm-up, then armed + offboard
        t = round(t + 0.1, 6)
        fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
        out = fsm.step(Inputs(t, (0.0, 0.0, 1.0), armed=True, offboard=True, landed=False))
    assert out.state is State.TAKEOFF
    t = round(t + 0.1, 6)
    fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
    out = fsm.step(Inputs(t, (0.0, 0.0, 1.0), armed=False, offboard=True, landed=False))
    assert Request.ARM not in out.requests
    assert out.state is State.ABORTED and fsm.aborted and fsm.abort_reason == "disarmed"


def test_b3_offboard_loss_in_flight_hands_over_without_reentry():
    fsm = airborne_fsm(now=0.0)
    out, _, t = run(fsm, 0.1, 2.0, drive_east(1.0))
    assert out.state is State.TRACK
    out, _, t = run(fsm, t, t + 2.0, drive_east(1.0), armed=True, offboard=False, landed=False)
    assert out.state is State.ABORTED and fsm.abort_reason == "offboard lost"
    assert Request.OFFBOARD not in out.requests and Request.ARM not in out.requests


def test_b3_mode_not_confirmed_aborts_instead_of_retrying_forever():
    fsm = _to_takeoff()
    t, requested = 0.0, set()
    for _ in range(200):                                  # 20 s, PX4 never confirms
        t = round(t + 0.1, 6)
        fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
        out = fsm.step(Inputs(t, (0.0, 0.0, 0.0), armed=False, offboard=False, landed=True))
        requested.update(out.requests)
    assert {Request.OFFBOARD, Request.ARM} <= requested    # it did ask
    assert out.state is State.ABORTED and fsm.abort_reason == "mode or arm not confirmed"
    assert out.requests == []


def test_b3_takeoff_that_never_reaches_altitude_lands():
    fsm = _to_takeoff()
    t = 0.0
    for _ in range(400):                                  # 40 s stuck at 2 m
        t = round(t + 0.1, 6)
        fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
        out = fsm.step(Inputs(t, (0.0, 0.0, 2.0), armed=True, offboard=True, landed=False))
    assert fsm.abort_reason == "takeoff timeout" and out.requests == [Request.LAND]


def test_b3_invalid_vehicle_status_freezes_then_drops_heartbeat():
    """Contract: with invalid vehicle status the FSM makes no transitions and
    no requests. It repeats the last setpoint for status_timeout, then
    returns setpoint None, telling the adapter to stop the offboard stream so
    PX4's own offboard-loss failsafe takes over."""
    fsm = airborne_fsm(now=0.0)
    out, _, t = run(fsm, 0.1, 1.0, drive_east(1.0))
    last = out.setpoint
    out = fsm.step(Inputs(t, (0.5, 0.0, 5.0), status_valid=False, **fly()))
    assert out.setpoint == last and out.requests == [] and out.state is State.TRACK
    out = fsm.step(Inputs(t + 1.5, (0.5, 0.0, 5.0), status_valid=False, **fly()))
    assert out.setpoint is None and out.requests == []


# ---- B4: goal detection ------------------------------------------------------

def test_b4_explicit_goal_signal_overrides_stop_heuristic():
    """If the repo publishes mission completion, a stationary UGV without it
    is not the goal."""
    fsm = airborne_fsm(now=0.0)
    stop_at_6 = lambda t: (min(6.0, 1.0 * t), 0.0)
    out, states, t = run(fsm, 0.1, 20.0, stop_at_6, uav_at=AT_5M,
                         armed=True, offboard=True, landed=False)
    # run() passes no goal flag; repeat with goal explicitly False
    fsm2 = airborne_fsm(now=0.0)
    t = 0.1
    while t <= 20.0:
        fsm2.on_ugv_pose(t, *stop_at_6(t), now=t)
        out2 = fsm2.step(Inputs(t, (*stop_at_6(t), 5.0), ugv_goal_reached=False, **fly()))
        t = round(t + 0.1, 6)
    assert State.ASSIST in states                         # heuristic fires
    assert out2.state is State.TRACK                      # explicit "not goal" wins
    out3 = fsm2.step(Inputs(t, (6.0, 0.0, 5.0), ugv_goal_reached=True, **fly()))
    assert out3.state is State.ASSIST


def test_b4_short_dropout_while_moving_does_not_look_like_a_stop():
    fsm = airborne_fsm(now=0.0)
    out, states, t = run(fsm, 0.1, 8.0, drive_east(0.5))
    t_gap = t + 0.8                                        # 0.8 s gap, under stale_timeout
    out, states2, _ = run(fsm, t_gap, t_gap + 6.0, drive_east(0.5))
    assert State.ASSIST not in states + states2


def test_b4_temporary_stop_longer_than_confirm_is_a_known_limitation():
    """Documented limitation: without a goal signal, a mid-route stop longer
    than the stop window plus stop_confirm enters ASSIST. The FSM returns to
    TRACK when the UGV drives off before the landing is committed."""
    fsm = airborne_fsm(Params(assist_time=30.0), now=0.0)
    pause = lambda t: (min(4.0, t) + max(0.0, t - 14.0), 0.0)  # stops 4-14 s, then drives
    out, states, _ = run(fsm, 0.1, 22.0, pause, uav_at=AT_5M)
    assert State.ASSIST in states and out.state is State.TRACK


# ---- B5: UAV position freshness ---------------------------------------------

def test_b5_old_uav_position_repeated_is_not_feedback():
    """Defect (rev 3): the same old position fed every tick counted as fresh."""
    fsm = airborne_fsm(now=0.0)
    t = 0.0
    for _ in range(25):                                    # 2.5 s, position stamp frozen at 0
        t = round(t + 0.1, 6)
        fsm.on_ugv_pose(t, 0.0, 0.0, now=t)
        out = fsm.step(Inputs(t, (0.0, 0.0, 5.0), uav_stamp=0.0, **fly()))
    assert fsm.abort_reason == "uav position lost" and out.requests == [Request.LAND]


def test_b5_invalid_flag_is_treated_as_no_position():
    fsm = airborne_fsm(now=0.0)
    out = fsm.step(Inputs(0.1, (0.0, 0.0, 5.0), uav_valid=False, **fly()))
    assert fsm._last_uav_t == 0.0          # invalid sample not counted as feedback


def test_b5_brief_uav_position_dropout_recovers():
    fsm = airborne_fsm(now=0.0)
    out, _, t = run(fsm, 0.1, 2.0, drive_east(1.0))
    fsm.on_ugv_pose(t, 2.0, 0.0, now=t)
    fsm.step(Inputs(t, (2.0, 0.0, 5.0), uav_stamp=t - 0.5, **fly()))   # 0.5 s old: ok
    out, _, _ = run(fsm, t + 0.1, t + 2.0, drive_east(1.0))
    assert out.state is State.TRACK and not fsm.aborted


# ---- B6: transitions ---------------------------------------------------------

def test_b6_done_after_normal_landing_requires_landed_and_disarmed():
    fsm, t = ugv_stopped_in_land()
    ax, ay = fsm._anchor
    fsm.on_ugv_pose(t, 6.0, 0.0, now=t)
    fsm.step(Inputs(t, (ax, ay, 2.0), **fly()))
    out = fsm.step(Inputs(t + 0.1, (ax, ay, 0.0), armed=True, offboard=False, landed=True))
    assert out.state is State.LAND and out.requests == [Request.DISARM]
    out = fsm.step(Inputs(t + 0.2, (ax, ay, 0.0), armed=False, offboard=False, landed=True))
    assert out.state is State.DONE and not fsm.aborted
