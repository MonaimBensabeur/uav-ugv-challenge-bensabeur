"""Unit tests for the mission state machine. No ROS, no simulator.

Run from ros2_ws/src/uav_ugv_tracker/:  python -m pytest -q
"""

import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_ugv_tracker.mission_fsm import (  # noqa: E402
    Inputs, MissionFSM, Params, Request, State, expanding_square,
    horizontal_distance,
)

DT = 0.1


def fly(armed=True, offboard=True, landed=False):
    return dict(armed=armed, offboard=offboard, landed=landed)


def airborne_fsm(params=None, ugv_xy=(0.0, 0.0), now=0.0):
    """FSM already in TRACK at 5 m with a fresh pose at ugv_xy."""
    fsm = MissionFSM(params)
    fsm.on_ugv_pose(now, *ugv_xy, now=now)
    fsm.step(Inputs(now, (0.0, 0.0, 0.0), armed=False, landed=True))
    out = fsm.step(Inputs(now, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.TRACK
    return fsm


def run(fsm, t0, t1, ugv_at, uav_at=None, sigma=0.0, seed=1, **flags):
    """Feed UGV poses and step the FSM every DT from t0 to t1.

    ugv_at(t) -> true UGV (x, y). uav_at(t, ugv) -> UAV position; defaults to
    hovering over the true UGV at the setpoint height. Gaussian noise sigma.
    Returns (last output, list of states, end time)."""
    rng = random.Random(seed)
    states, out, t = [], None, t0
    flags = flags or fly()
    while t <= t1 + 1e-9:
        ux, uy = ugv_at(t)
        fsm.on_ugv_pose(t, ux + rng.gauss(0, sigma), uy + rng.gauss(0, sigma), now=t)
        z = out.setpoint[2] if out and out.setpoint else 5.0
        uav = uav_at(t, (ux, uy)) if uav_at else (ux, uy, z)
        out = fsm.step(Inputs(t, uav, **flags))
        states.append(out.state)
        t = round(t + DT, 6)
    return out, states, t


AT_5M = lambda _t, u: (u[0], u[1], 5.0)   # UAV held at 5 m: never "low"


def drive_east(speed, t_start=0.0, x0=0.0):
    return lambda t: (x0 + speed * max(0.0, t - t_start), 0.0)


# ---- start-up --------------------------------------------------------------

def test_no_uav_position_gives_no_setpoint():
    out = MissionFSM().step(Inputs(0.0, None))
    assert out.state is State.SEARCH and out.setpoint is None


def test_waits_on_ground_without_pose():
    fsm = MissionFSM()
    for k in range(20):
        out = fsm.step(Inputs(k * DT, (1.0, 2.0, 0.0)))
    assert out.state is State.SEARCH
    assert out.setpoint == (1.0, 2.0, 0.0)
    assert not out.requests


def test_no_arm_request_before_stream_warmup():
    fsm = MissionFSM(Params(stream_warmup=1.0))
    fsm.on_ugv_pose(0.0, 5.0, 5.0, now=0.0)
    out = fsm.step(Inputs(0.0, (1.0, 2.0, 0.0)))
    assert out.state is State.TAKEOFF
    assert out.setpoint == (1.0, 2.0, 5.0)        # setpoints stream from tick 1
    assert out.requests == []                     # but no mode/arm yet
    out = fsm.step(Inputs(0.9, (1.0, 2.0, 0.0)))
    assert out.requests == []


def test_takeoff_requests_offboard_then_arm_in_order():
    fsm = MissionFSM(Params(stream_warmup=1.0))
    fsm.on_ugv_pose(0.0, 5.0, 5.0, now=0.0)
    fsm.step(Inputs(0.0, (1.0, 2.0, 0.0)))
    out = fsm.step(Inputs(1.0, (1.0, 2.0, 0.0)))
    assert out.requests == [Request.OFFBOARD, Request.ARM]
    out = fsm.step(Inputs(1.1, (1.0, 2.0, 0.0), armed=False, offboard=True))
    assert out.requests == [Request.ARM]


def test_takeoff_completes_into_track():
    fsm = MissionFSM()
    fsm.on_ugv_pose(0.0, 5.0, 5.0, now=0.0)
    fsm.step(Inputs(0.0, (0.0, 0.0, 0.0)))
    out = fsm.step(Inputs(0.5, (0.0, 0.0, 3.0), **fly()))
    assert out.state is State.TAKEOFF and not out.requests
    out = fsm.step(Inputs(0.6, (0.0, 0.0, 4.75), **fly()))
    assert out.state is State.TRACK
    assert out.setpoint == (5.0, 5.0, 5.0)


# ---- tracking and staleness -----------------------------------------------

def test_track_setpoint_follows_ugv_at_track_altitude():
    fsm = airborne_fsm(Params(ema_alpha=1.0))
    fsm.on_ugv_pose(0.1, 3.0, -2.0, now=0.1)
    out = fsm.step(Inputs(0.1, (0.0, 0.0, 5.0), **fly()))
    assert out.setpoint == (3.0, -2.0, 5.0)


def test_stale_boundary_is_strictly_more_than_timeout():
    fsm = airborne_fsm()
    out = fsm.step(Inputs(1.0, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.TRACK                # age 1.0 s: not stale yet
    out = fsm.step(Inputs(1.01, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.HOLD


def test_hold_hovers_where_it_was_and_resumes_track():
    fsm = airborne_fsm()
    out = fsm.step(Inputs(1.5, (2.0, 1.0, 5.0), **fly()))
    assert out.state is State.HOLD
    assert out.setpoint == (2.0, 1.0, 5.0)
    fsm.on_ugv_pose(2.0, 4.0, 4.0, now=2.0)
    out = fsm.step(Inputs(2.0, (2.0, 1.0, 5.0), **fly()))
    assert out.state is State.TRACK


def test_hold_times_out_into_airborne_search_then_back_to_track():
    p = Params(hold_timeout=3.0)
    fsm = airborne_fsm(p)
    fsm.step(Inputs(1.5, (0.0, 0.0, 5.0), **fly()))          # HOLD at 1.5
    out = fsm.step(Inputs(4.4, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.HOLD
    out = fsm.step(Inputs(4.6, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.SEARCH
    assert out.setpoint[2] == p.track_alt
    fsm.on_ugv_pose(6.0, 1.0, 1.0, now=6.0)
    out = fsm.step(Inputs(6.0, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.TRACK                # not TAKEOFF: already flying


def test_search_advances_through_waypoints():
    fsm = airborne_fsm(Params(search_step=4.0))
    fsm.step(Inputs(1.5, (0.0, 0.0, 5.0), **fly()))
    out = fsm.step(Inputs(5.0, (0.0, 0.0, 5.0), **fly()))    # SEARCH, at center
    assert out.state is State.SEARCH
    assert out.setpoint[:2] == (4.0, 0.0)          # first leg east
    out = fsm.step(Inputs(5.1, (4.0, 0.0, 5.0), **fly()))
    assert out.setpoint[:2] == (4.0, 4.0)          # then north


def test_takeoff_waits_for_offboard_confirmation():
    fsm = MissionFSM()
    fsm.on_ugv_pose(0.0, 5.0, 5.0, now=0.0)
    fsm.step(Inputs(0.0, (0.0, 0.0, 0.0)))
    out = fsm.step(Inputs(0.6, (0.0, 0.0, 5.0), armed=True, offboard=False,
                          landed=False))
    assert out.state is State.TAKEOFF               # pilot took over: no TRACK


def test_hold_timeout_boundary():
    fsm = airborne_fsm(Params(hold_timeout=3.0))
    fsm.step(Inputs(1.5, (0.0, 0.0, 5.0), **fly()))          # HOLD entered at 1.5
    assert fsm.step(Inputs(4.5, (0.0, 0.0, 5.0), **fly())).state is State.HOLD
    assert fsm.step(Inputs(4.51, (0.0, 0.0, 5.0), **fly())).state is State.SEARCH


def test_future_tolerance_boundary():
    fsm = MissionFSM(Params(future_tolerance=0.2))
    assert fsm.on_ugv_pose(1.2, 0, 0, now=1.0)               # exactly at limit
    fsm2 = MissionFSM(Params(future_tolerance=0.2))
    assert not fsm2.on_ugv_pose(1.21, 0, 0, now=1.0)


def test_lost_uav_position_mid_flight_keeps_last_setpoint():
    fsm = airborne_fsm()
    out = fsm.step(Inputs(0.5, None, **fly()))
    # final contract (R5): brief gap keeps the heartbeat on the last setpoint
    assert out.setpoint is not None and out.stream and out.state is State.TRACK


def test_in_flight_disarm_ends_mission():
    fsm = airborne_fsm()
    fsm.on_ugv_pose(0.5, 1.0, 0.0, now=0.5)
    out = fsm.step(Inputs(0.5, (0.0, 0.0, 3.0), armed=False, landed=False))
    assert out.state is State.ABORTED and fsm.aborted


# ---- pose validation -------------------------------------------------------

def test_rejects_duplicate_and_out_of_order_stamps():
    fsm = MissionFSM()
    assert fsm.on_ugv_pose(1.0, 0, 0, now=1.0)
    assert not fsm.on_ugv_pose(1.0, 9, 9, now=1.1)
    assert not fsm.on_ugv_pose(0.9, 9, 9, now=1.1)
    assert fsm.ugv.raw == (0, 0)


def test_rejects_pose_that_arrives_already_stale():
    fsm = MissionFSM()
    assert not fsm.on_ugv_pose(1.0, 0, 0, now=2.5)
    assert fsm.ugv.last_stamp is None


def test_rejects_future_stamp():
    fsm = MissionFSM()
    assert not fsm.on_ugv_pose(5.0, 0, 0, now=1.0)


def test_delayed_but_recent_pose_is_accepted():
    fsm = MissionFSM()
    assert fsm.on_ugv_pose(1.0, 0, 0, now=1.3)     # 300 ms latency
    assert fsm.ugv.is_fresh(1.3)


def test_smoothing_restarts_after_dropout():
    fsm = MissionFSM(Params(ema_alpha=0.5))
    fsm.on_ugv_pose(0.0, 0.0, 0.0, now=0.0)
    fsm.on_ugv_pose(0.1, 2.0, 0.0, now=0.1)
    assert fsm.ugv.smoothed == (1.0, 0.0)
    fsm.on_ugv_pose(3.0, 10.0, 0.0, now=3.0)       # 2.9 s gap
    assert fsm.ugv.smoothed == (10.0, 0.0)


# ---- goal detection ---------------------------------------------------------

def test_stationary_ugv_at_start_does_not_trigger_assist():
    fsm = airborne_fsm()
    out, states, _ = run(fsm, 0.1, 30.0, lambda t: (0.0, 0.0), sigma=0.3)
    assert State.ASSIST not in states


def test_speed_estimate_on_constant_speed():
    fsm = airborne_fsm()
    run(fsm, 0.1, 10.0, drive_east(0.5))
    assert abs(fsm.ugv.speed() - 0.5) < 0.02


def drive_then_stop(speed=1.0, drive_s=6.0):
    def ugv(t):
        return (speed * min(t, drive_s), 0.0)
    return ugv


def test_moving_then_stopping_enters_assist():
    fsm = airborne_fsm()
    out, states, t = run(fsm, 0.1, 20.0, drive_then_stop())
    assert State.ASSIST in states
    first = states.index(State.ASSIST) * DT + 0.1
    assert first <= 6.0 + 6.0 + 2.0 + 0.5           # stop + window + confirm
    assert out.setpoint[2] == fsm.p.assist_alt


def test_assist_waits_for_stop_confirmation():
    """ASSIST only after the speed estimate has stayed below stop_speed for
    stop_confirm seconds, not on the first slow reading."""
    p = Params(stop_confirm=2.0)
    fsm = airborne_fsm(p)
    ugv = drive_then_stop()
    t, first_slow, entered = 0.1, None, None
    while t < 25.0 and entered is None:
        x, y = ugv(t)
        fsm.on_ugv_pose(t, x, y, now=t)
        out = fsm.step(Inputs(t, (x, y, 5.0), **fly()))
        if first_slow is None and fsm.ugv.is_stopped():
            first_slow = t
        if out.state is State.ASSIST:
            entered = t
        t = round(t + DT, 6)
    assert first_slow is not None and entered is not None
    assert entered - first_slow >= p.stop_confirm - 1e-6


def test_gaussian_noise_stop_still_detected():
    """Review finding B2: sigma 0.3 m Gaussian noise. Detection must happen
    within window + confirm (+1 s) after the stop, for several seeds."""
    for seed in range(10):
        fsm = airborne_fsm()
        _, states, _ = run(fsm, 0.1, 25.0, drive_then_stop(), sigma=0.3, seed=seed)
        assert State.ASSIST in states, f"seed {seed}"
        first = states.index(State.ASSIST) * DT + 0.1
        assert first <= 6.0 + 6.0 + 2.0 + 1.0, f"seed {seed}: {first:.1f} s"


def test_slow_ugv_is_not_mistaken_for_stopped():
    """Review finding B1: a UGV creeping at 0.2 or 0.3 m/s with sigma 0.3 m
    noise must never trigger ASSIST over two minutes."""
    for speed in (0.2, 0.3):
        for seed in range(3):
            fsm = airborne_fsm()
            run(fsm, 0.1, 5.0, drive_east(1.0))            # has_moved satisfied
            _, states, _ = run(fsm, 5.1, 125.0,
                               drive_east(speed, t_start=5.0, x0=5.0),
                               sigma=0.3, seed=seed)
            assert State.ASSIST not in states, f"{speed} m/s seed {seed}"


def test_assist_returns_to_track_if_ugv_moves_again():
    fsm = airborne_fsm()
    _, states, t = run(fsm, 0.1, 20.0, drive_then_stop(), uav_at=AT_5M)
    assert states[-1] is State.ASSIST
    out, states, _ = run(fsm, t, t + 5.0, drive_east(1.0, t_start=t, x0=6.0))
    assert State.TRACK in states


def test_dropout_in_assist_holds_at_assist_height():
    fsm = airborne_fsm()
    _, states, t = run(fsm, 0.1, 20.0, drive_then_stop(), uav_at=AT_5M)
    assert states[-1] is State.ASSIST
    out = fsm.step(Inputs(t + 1.5, (6.0, 0.0, 2.0), **fly()))   # no pose for 1.5 s
    assert out.state is State.HOLD
    assert out.setpoint == (6.0, 0.0, 2.0)          # stays low, does not climb


def test_stale_stopped_ugv_never_triggers_assist():
    """A UGV that stops and then goes silent must give HOLD, not ASSIST."""
    fsm = airborne_fsm()
    run(fsm, 0.1, 6.0, drive_then_stop(), uav_at=AT_5M)  # drive, then stop at 6 s
    t, states = 6.1, []
    while t < 20.0:                                  # no more poses at all
        states.append(fsm.step(Inputs(t, (6.0, 0.0, 5.0), **fly())).state)
        t = round(t + DT, 6)
    assert State.ASSIST not in states and State.HOLD in states


def test_land_aborts_to_track_if_ugv_drives_off():
    fsm = airborne_fsm(Params(assist_time=1.0))
    _, states, t = run(fsm, 0.1, 20.0, drive_then_stop(), uav_at=AT_5M)
    out, states, t = run(fsm, t, t + 1.5, lambda _: (6.0, 0.0),
                         uav_at=lambda _t, u: (u[0], u[1], 2.0))
    assert out.state is State.LAND
    # UAV still repositioning (not yet over the landing spot) when the UGV leaves
    out, states, _ = run(fsm, t, t + 5.0, drive_east(1.0, t_start=t, x0=6.0),
                         uav_at=lambda _t, u: (6.0, 0.0, 2.0))
    assert State.TRACK in states


def test_assist_land_disarm_sequence():
    p = Params(assist_time=5.0)
    fsm = airborne_fsm(p)
    _, states, t = run(fsm, 0.1, 20.0, drive_then_stop(), uav_at=AT_5M)
    assert states[-1] is State.ASSIST
    # hover low over the UGV for assist_time
    out, states, t = run(fsm, t, t + 5.5, lambda _: (6.0, 0.0),
                         uav_at=lambda _t, u: (u[0], u[1], 2.0))
    assert out.state is State.LAND
    # UGV drove east, so its right-hand side is south: landing point (6, -1)
    assert out.setpoint[2] == 2.0
    assert abs(out.setpoint[0] - 6.0) < 1e-6 and abs(out.setpoint[1] + 1.0) < 1e-6
    assert Request.LAND not in out.requests         # not over the spot yet
    out = fsm.step(Inputs(t, (6.0, -0.9, 2.0), **fly()))
    assert out.requests == [Request.LAND]
    out = fsm.step(Inputs(t + 3, (6.0, -0.9, 0.0), **fly(landed=True)))
    assert out.requests == [Request.DISARM]
    out = fsm.step(Inputs(t + 4, (6.0, -0.9, 0.0), armed=False, landed=True))
    assert out.state is State.DONE and not fsm.aborted


# ---- search pattern ---------------------------------------------------------

def test_expanding_square_shape():
    pts = expanding_square((10.0, 10.0), 2.0, 5.0)
    rel = [(x - 10.0, y - 10.0) for x, y in pts]
    assert rel[:5] == [(0, 0), (2, 0), (2, 2), (-2, 2), (-2, -2)]
    assert all(max(abs(x), abs(y)) <= 5.0 for x, y in rel)


# ---- whole mission against a crude kinematic UAV ---------------------------
# Logic checks only. The UAV is a point that moves toward its setpoint at up to
# uav_speed per axis. This says nothing about PX4 dynamics; SITL is pending.

ROUTE = [(0, 0), (20, 0), (20, 15), (35, 15)]


def simulate(dropouts=(), speed=1.0, sigma=0.2, seed=7, uav_speed=3.0,
             route=ROUTE, wait=3.0, tmax=200.0, params=None, uav_start=(0.0, 0.0),
             log=None):
    """Point-mass closed loop (logic only, not PX4). `log(t, fsm, out, uav,
    ugv, ugv_fresh)` is called every tick if given."""
    rng = random.Random(seed)
    p = params or Params()
    fsm = MissionFSM(p)
    uav = [float(uav_start[0]), float(uav_start[1]), 0.0]
    armed = offboard = False
    seg, ugv = 0, [float(route[0][0]), float(route[0][1])]
    trace, t = [], 0.0
    while t < tmax and fsm.state is not State.DONE:
        if seg < len(route) - 1 and t > wait:
            gx, gy = route[seg + 1]
            d = math.hypot(gx - ugv[0], gy - ugv[1])
            if d < speed * DT:
                ugv = [float(gx), float(gy)]
                seg += 1
            else:
                ugv[0] += speed * DT * (gx - ugv[0]) / d
                ugv[1] += speed * DT * (gy - ugv[1]) / d
        if not any(a <= t < b for a, b in dropouts):
            fsm.on_ugv_pose(t, ugv[0] + rng.gauss(0, sigma),
                            ugv[1] + rng.gauss(0, sigma), now=t)
        out = fsm.step(Inputs(t, tuple(uav), armed=armed, offboard=offboard,
                              landed=uav[2] < 0.05))
        if Request.OFFBOARD in out.requests:
            offboard = True
        if Request.ARM in out.requests and offboard:
            armed = True
        if Request.LAND in out.requests:
            out.setpoint = (uav[0], uav[1], 0.0)
        if Request.DISARM in out.requests:
            armed = False
        if armed and out.setpoint:
            for i in range(3):
                e = out.setpoint[i] - uav[i]
                uav[i] += max(-uav_speed * DT, min(uav_speed * DT, e))
        if log is not None:
            log(t, fsm, out, tuple(uav), tuple(ugv), fsm.ugv.is_fresh(t))
        trace.append((t, out.state, horizontal_distance(uav[:2], ugv)))
        t = round(t + DT, 6)
    return fsm, trace, uav, ugv, armed


def track_errors(trace):
    return [e for _, s, e in trace if s is State.TRACK]


def test_full_mission_completes_and_lands_beside_ugv():
    fsm, trace, uav, ugv, armed = simulate(dropouts=[(25.0, 27.5)])
    assert fsm.state is State.DONE and not fsm.aborted
    assert State.HOLD in [s for _, s, _ in trace]
    d = horizontal_distance(uav[:2], ugv)
    assert fsm.p.min_land_clearance <= d <= 1.5     # beside, not on top
    assert not armed


def test_strict_max_track_error_without_dropout():
    """Requirement: within 2 m while tracking. Strict: every TRACK tick."""
    _, trace, _, _, _ = simulate(dropouts=())
    errors = track_errors(trace)
    print(f"no dropout: mean {sum(errors)/len(errors):.2f} m, max {max(errors):.2f} m")
    assert max(errors) <= 2.0


def test_strict_max_track_error_with_short_dropout():
    """1.5 s blackout at 1 m/s: the gap on reacquisition stays under 2 m."""
    _, trace, _, _, _ = simulate(dropouts=[(25.0, 26.5)])
    errors = track_errors(trace)
    print(f"1.5 s dropout: max {max(errors):.2f} m")
    assert max(errors) <= 2.0


@pytest.mark.xfail(strict=True, reason=(
    "KNOWN FAILURE of the strict 2 m reading. HOLD hovers in place, as the brief "
    "requires, so after a 2.5 s blackout at 1 m/s the UGV is about 2.5 m away "
    "when tracking resumes. A strict every-tick limit breaks once the UGV travels "
    "more than about 2.1 m during a dropout (about 2.1 s at 1 m/s). The brief "
    "scores mean error during TRACK, which this case passes."))
def test_strict_max_track_error_with_long_dropout():
    _, trace, _, _, _ = simulate(dropouts=[(25.0, 27.5)])
    errors = track_errors(trace)
    print(f"2.5 s dropout: max {max(errors):.2f} m")
    assert max(errors) <= 2.0


def test_reacquisition_after_dropout():
    """After the pose returns: TRACK on the first fresh sample, error back
    inside 2 m within 3 s, and inside 2 m for the rest of the drive."""
    drop_end = 27.5
    _, trace, _, _, _ = simulate(dropouts=[(25.0, drop_end)])
    first_track = next(t for t, s, _ in trace if t >= drop_end and s is State.TRACK)
    assert first_track - drop_end <= DT + 1e-9           # brief: within 5 s
    inside = next(t for t, s, e in trace if t >= first_track and e <= 2.0)
    assert inside - drop_end <= 3.0
    after = [e for t, s, e in trace if t >= inside and s is State.TRACK]
    assert max(after) <= 2.0


# ---- missing UAV position --------------------------------------------------

def test_brief_position_loss_in_air_does_not_abort():
    fsm = airborne_fsm(Params(uav_pos_timeout=1.0))
    fsm.on_ugv_pose(0.5, 0.0, 0.0, now=0.5)
    fsm.step(Inputs(0.5, (0.0, 0.0, 5.0), **fly()))
    out = fsm.step(Inputs(1.2, None, **fly()))            # 0.7 s without position
    assert out.stream and out.requests == [] and not fsm.aborted   # R5 contract
    fsm.on_ugv_pose(1.3, 0.0, 0.0, now=1.3)
    out = fsm.step(Inputs(1.3, (0.0, 0.0, 5.0), **fly()))
    assert out.state is State.TRACK


def test_position_loss_in_air_triggers_emergency_land():
    fsm = airborne_fsm(Params(uav_pos_timeout=1.0))
    fsm.step(Inputs(0.5, (0.0, 0.0, 5.0), **fly()))
    out = fsm.step(Inputs(1.6, None, **fly()))            # 1.1 s without position
    assert out.state is State.LAND and out.requests == [Request.LAND]
    assert out.setpoint is None and fsm.aborted
    out = fsm.step(Inputs(2.0, (0.0, 0.0, 3.0), **fly()))  # position back: keep landing
    assert out.requests == [Request.LAND]
    out = fsm.step(Inputs(8.0, None, **fly(landed=True)))
    assert out.requests == [Request.DISARM]
    out = fsm.step(Inputs(9.0, None, armed=False, landed=True))
    assert out.state is State.ABORTED


def test_position_loss_on_ground_never_lands():
    fsm = MissionFSM()
    fsm.step(Inputs(0.0, (0.0, 0.0, 0.0)))
    out = fsm.step(Inputs(5.0, None, armed=False, landed=True))
    assert out.requests == [] and not fsm.aborted


# ---- landing-point safety ---------------------------------------------------

def test_unsafe_landing_geometry_is_rejected():
    with pytest.raises(ValueError):
        MissionFSM(Params(land_distance=1.3))           # 1.3 + 0.3 > 1.5 radius
    with pytest.raises(ValueError):
        MissionFSM(Params(land_distance=0.9, min_land_clearance=0.7))  # 0.6 < 0.7
    with pytest.raises(ValueError):
        MissionFSM(Params(resume_speed=0.05))           # no hysteresis


def ugv_stopped_in_land(params=None):
    """FSM in LAND after the UGV drove east 6 m and stopped at (6, 0)."""
    fsm = airborne_fsm(params or Params(assist_time=1.0))
    _, _, t = run(fsm, 0.1, 20.0, drive_then_stop(), uav_at=AT_5M)
    out, _, t = run(fsm, t, t + 1.5, lambda _: (6.0, 0.0),
                    uav_at=lambda _t, u: (u[0], u[1], 2.0))
    assert out.state is State.LAND
    return fsm, t


def test_landing_point_is_beside_ugv_relative_to_heading():
    fsm, _ = ugv_stopped_in_land()
    assert fsm.land_heading_known
    ax, ay = fsm._anchor
    assert abs(ax - 6.0) < 0.05 and abs(ay + 1.0) < 0.05   # right of an eastbound UGV


def test_landing_point_falls_back_without_heading():
    fsm = MissionFSM()
    fsm.ugv.smoothed = (2.0, 3.0)
    assert fsm._landing_point() == (3.0, 3.0) and not fsm.land_heading_known


def test_reposition_timeout_lands_if_spot_is_safe():
    fsm, t = ugv_stopped_in_land(Params(assist_time=1.0, land_reposition_timeout=5.0))
    stuck = (6.45, -0.9)                                # 0.47 m off the spot, 1.0 m from UGV
    out, _, t = run(fsm, t, t + 4.0, lambda _: (6.0, 0.0),
                    uav_at=lambda *_: (*stuck, 2.0))
    assert Request.LAND not in out.requests             # still trying to reach it
    out, _, t = run(fsm, t, t + 2.0, lambda _: (6.0, 0.0),
                    uav_at=lambda *_: (*stuck, 2.0))
    assert out.requests == [Request.LAND] and not fsm.land_blocked


def test_reposition_timeout_never_lands_on_the_ugv():
    fsm, t = ugv_stopped_in_land(Params(assist_time=1.0, land_reposition_timeout=5.0))
    stuck = (6.3, -0.2)                                 # only 0.36 m from the UGV
    out, _, t = run(fsm, t, t + 7.0, lambda _: (6.0, 0.0),
                    uav_at=lambda *_: (*stuck, 2.0))
    assert Request.LAND not in out.requests
    assert fsm.land_blocked and out.state is State.LAND


def test_spot_reached_but_ugv_shifted_reaims_instead_of_landing():
    fsm, t = ugv_stopped_in_land()
    t0 = t
    # UAV still 1 m short of the spot while the UGV creeps 0.8 m south at
    # 0.1 m/s (below resume speed, so no abort to TRACK)
    out, _, t = run(fsm, t, t + 8.0, lambda tt: (6.0, -0.8 * min(1.0, (tt - t0) / 8.0)),
                    uav_at=lambda *_: (6.0, -2.0, 2.0))
    assert out.state is State.LAND and Request.LAND not in out.requests
    # UAV now reaches the original spot, which is 0.2 m from the UGV
    out, _, t = run(fsm, t, t + 0.3, lambda _: (6.0, -0.8),
                    uav_at=lambda *_: (6.0, -1.0, 2.0))
    assert Request.LAND not in out.requests             # unsafe: not landed
    ax, ay = fsm._anchor
    assert ay < -1.6                                     # re-aimed beside the new position


def test_descent_timeout_is_flagged():
    fsm, t = ugv_stopped_in_land(Params(assist_time=1.0, land_descent_timeout=10.0))
    out = fsm.step(Inputs(t, (6.0, -1.0, 2.0), **fly()))
    assert out.requests == [Request.LAND]
    out = fsm.step(Inputs(t + 11.0, (6.0, -1.0, 1.5), **fly()))   # still airborne
    assert fsm.land_descent_timed_out and out.requests == [Request.LAND]


@pytest.mark.xfail(strict=True, reason=(
    "KNOWN FAILURE of the strict 2 m reading. TRACK starts when the UAV reaches "
    "5 m above its takeoff point, so the first TRACK ticks carry the takeoff "
    "offset: 3 m away gives 2.7 m. Any takeoff more than about 2.3 m from the "
    "UGV breaks a strict every-tick limit. The brief scores mean error during "
    "TRACK, which this case passes."))
def test_strict_max_track_error_with_offset_takeoff():
    _, trace, _, _, _ = simulate(uav_start=(3.0, 0.0))
    errors = track_errors(trace)
    print(f"3 m takeoff offset: first TRACK error {errors[0]:.2f} m, max {max(errors):.2f} m")
    assert max(errors) <= 2.0
