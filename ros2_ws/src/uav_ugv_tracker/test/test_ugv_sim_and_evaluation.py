"""Tests for the stand-in UGV model and the CSV scorer. No ROS needed.

The closed-loop test drives the real MissionFSM with the stand-in UGV's
default scenario (route, start delay, noise, dropouts) and a point-mass UAV,
writes the real CSV, and scores it. Logic only: not PX4 or Gazebo.
"""

import csv
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from uav_ugv_tracker.evaluation import score_file, score_rows  # noqa: E402
from uav_ugv_tracker.integration.csv_logger import CsvLogger, row  # noqa: E402
from uav_ugv_tracker.sim.ugv_route import (DEFAULTS, Dropouts, NoisyGps, UgvRoute,  # noqa: E402
                                            pairs)
from test_mission_fsm import simulate  # noqa: E402


# ---- route model -------------------------------------------------------------
def test_pairs_and_validation():
    assert pairs([1, 2, 3, 4]) == [(1.0, 2.0), (3.0, 4.0)]
    with pytest.raises(ValueError):
        pairs([1, 2, 3])
    with pytest.raises(ValueError):
        UgvRoute([(0, 0)], 1.0)
    with pytest.raises(ValueError):
        UgvRoute([(0, 0), (1, 0)], 0.0)


def test_route_waits_drives_and_stops_at_goal():
    r = UgvRoute([(0, 0), (10, 0), (10, 10)], speed=2.0, start_delay=5.0)
    assert r.length == 20.0 and r.arrival_time == 15.0
    assert r.state(0.0)[:2] == (0.0, 0.0) and r.state(5.0)[:2] == (0.0, 0.0)
    x, y, yaw, done = r.state(7.5)
    assert (x, y, done) == (5.0, 0.0, False) and yaw == 0.0
    x, y, yaw, done = r.state(12.5)
    assert (x, y) == (10.0, 5.0) and math.isclose(yaw, math.pi / 2) and not done
    assert r.state(15.0)[3] and r.state(99.0)[:2] == (10.0, 10.0)


def test_dropout_windows_are_half_open():
    d = Dropouts([10.0, 2.0])
    assert not d.active(9.99) and d.active(10.0) and d.active(11.99) and not d.active(12.0)
    assert not Dropouts().active(0.0)


def test_noise_is_seeded_and_zero_std_is_exact():
    a, b = NoisyGps(0.3, seed=4), NoisyGps(0.3, seed=4)
    assert [a.apply(1, 1) for _ in range(3)] == [b.apply(1, 1) for _ in range(3)]
    assert NoisyGps(0.0).apply(2.0, 3.0) == (2.0, 3.0)


# ---- scorer ------------------------------------------------------------------
def _rows(spec):
    """spec: list of (t, state, dist, ugv_fresh)."""
    return [{"t": f"{t}", "state": s, "horiz_dist_m": "" if d is None else f"{d}",
             "ugv_fresh": str(int(f))} for t, s, d, f in spec]


def test_scorer_passes_a_clean_mission():
    s = score_rows(_rows([(0, "SEARCH", None, 1), (1, "TAKEOFF", 2.5, 1), (2, "TRACK", 1.0, 1),
                          (3, "TRACK", 0.5, 1), (4, "HOLD", 0.8, 0), (5, "HOLD", 0.9, 1),
                          (6, "TRACK", 0.6, 1), (7, "ASSIST", 0.2, 1), (8, "LAND", 1.0, 1),
                          (9, "DONE", 1.0, 1)]))
    assert s.passed, s.checks
    assert s.acquisition_time == 2.0 and s.recoveries == [1.0]
    assert math.isclose(s.mean_track_error, 0.7)


def test_scorer_fails_slow_recovery_missing_done_and_far_landing():
    s = score_rows(_rows([(0, "TRACK", 0.5, 1), (1, "HOLD", 0.5, 0), (2, "HOLD", 0.5, 1),
                          (8, "TRACK", 0.5, 1), (9, "LAND", 2.0, 1)]))
    assert s.recoveries == [6.0]
    assert not s.checks["every dropout recovered within 5 s"]
    assert not s.checks["ends DONE (landed, disarmed)"]
    assert not s.checks["final distance <= 1.5 m"]
    assert not s.checks["ASSIST reached"]
    assert not s.passed


def test_scorer_counts_a_hold_that_never_recovers():
    s = score_rows(_rows([(0, "TRACK", 0.5, 1), (1, "HOLD", 0.5, 0), (2, "ABORTED", 0.5, 0)]))
    assert s.unrecovered_holds == 1 and not s.passed


def test_scorer_rejects_an_empty_log():
    assert not score_rows([]).passed


# ---- closed loop: default stand-in scenario through the real FSM ------------
def test_default_scenario_closed_loop_passes_project_scorer(tmp_path):
    p = DEFAULTS
    flat = p["dropouts"]
    dropouts = [(flat[i], flat[i] + flat[i + 1]) for i in range(0, len(flat), 2)]
    path = tmp_path / "log.csv"
    logger = CsvLogger(str(path))

    def log(t, fsm, out, uav, ugv, fresh):
        logger.write(row(t, out, uav, fsm.ugv.smoothed, fresh, fsm.abort_reason or ""))

    fsm, *_ = simulate(dropouts=dropouts, speed=p["speed"], sigma=p["noise_std"],
                       route=pairs(p["waypoints"]), wait=p["start_delay"], log=log)
    logger.close()
    s = score_file(str(path))
    assert fsm.state.value == "DONE"
    assert s.passed, s.checks
    assert len(s.recoveries) == len(dropouts)
    with open(path) as f:
        states = {r["state"] for r in csv.DictReader(f)}
    assert {"TAKEOFF", "TRACK", "HOLD", "ASSIST", "LAND", "DONE"} <= states
