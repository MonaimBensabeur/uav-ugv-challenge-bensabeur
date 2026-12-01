"""CSV logger and pure helper tests (no ROS)."""

import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from uav_ugv_tracker.integration.csv_logger import COLUMNS, CsvLogger, row  # noqa: E402
from uav_ugv_tracker.mission_fsm import MissionFSM, Output, State, landing_offset, track_setpoint  # noqa: E402


def test_track_setpoint_is_above_ugv():
    assert track_setpoint((3.0, -2.0), 5.0) == (3.0, -2.0, 5.0)


def test_landing_offset_right_of_heading_and_fallback():
    x, y = landing_offset((0.0, 0.0), 0.0, 1.0, -90.0)        # heading east -> right is south
    assert math.isclose(x, 0.0, abs_tol=1e-12) and math.isclose(y, -1.0)
    assert landing_offset((1.0, 1.0), None, 1.0, -90.0) == (2.0, 1.0)


def test_status_reports_state_and_reason():
    st = MissionFSM().status()
    assert st["state"] == "SEARCH" and st["abort_reason"] == "" and not st["aborted"]


def test_row_computes_distance_and_blanks_unknowns():
    r = row(1.0, Output(State.TRACK, (0, 0, 5)), (3.0, 4.0, 5.0), (0.0, 0.0), True)
    assert r["horiz_dist_m"] == "5.000" and r["ugv_fresh"] == 1
    r = row(1.0, Output(State.SEARCH, None), None, None, False)
    assert r["horiz_dist_m"] == "" and r["uav_valid"] == 0
    assert set(r) == set(COLUMNS)


def test_logger_writes_header_rows_and_transitions(tmp_path):
    path = tmp_path / "log.csv"
    lg = CsvLogger(str(path))
    assert lg.write(row(0.0, Output(State.SEARCH, None), None, None, False)) == "0.000 s: None -> SEARCH"
    assert lg.write(row(0.1, Output(State.SEARCH, None), None, None, False)) is None
    assert lg.write(row(0.2, Output(State.TAKEOFF, (0, 0, 5)), (0, 0, 0), (0, 0), True)).endswith("SEARCH -> TAKEOFF")
    lg.close()
    rows = list(csv.DictReader(open(path)))
    assert len(rows) == 3 and rows[2]["state"] == "TAKEOFF"


def test_smoke_mission_runs_full_sequence(tmp_path):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import smoke_mission
    fsm = smoke_mission.main(str(tmp_path))
    text = (tmp_path / "smoke_mission_summary.txt").read_text()
    assert fsm.state is State.DONE and not fsm.aborted
    for step in ("TAKEOFF -> TRACK", "TRACK -> HOLD", "HOLD -> TRACK", "TRACK -> ASSIST",
                 "ASSIST -> LAND", "LAND -> DONE"):
        assert step in text
