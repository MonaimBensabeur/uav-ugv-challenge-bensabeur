"""Repository-independent numerical smoke test of the full mission.

NOT a Gazebo, PX4 or official evaluation result. The UAV is a point mass
that moves toward the setpoint at up to 3 m/s per axis; arming, offboard and
landing are idealised. It exercises the real mission_fsm.py and the real CSV
logger on the route used by the unit tests, with one 1.5 s UGV pose dropout.

Run from ros2_ws/src/uav_ugv_tracker/:  python3 smoke_mission.py [output_dir]
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "test"))

from uav_ugv_tracker.integration.csv_logger import CsvLogger, row  # noqa: E402
from uav_ugv_tracker.mission_fsm import State, horizontal_distance  # noqa: E402
from test_mission_fsm import simulate  # noqa: E402

DROPOUT = (30.0, 31.5)


def main(out_dir="."):
    os.makedirs(out_dir, exist_ok=True)
    logger = CsvLogger(os.path.join(out_dir, "smoke_mission_trace.csv"))
    transitions, samples = [], []

    def log(t, fsm, out, uav, ugv, fresh):
        change = logger.write(row(t, out, uav, ugv[:2], fresh, fsm.abort_reason or ""))
        if change:
            transitions.append(change)
        samples.append((t, out.state, horizontal_distance(uav[:2], ugv), uav, ugv))

    fsm, _, uav, ugv, armed = simulate(dropouts=[DROPOUT], log=log)
    logger.close()

    track = [d for t, s, d, *_ in samples if s is State.TRACK]
    first_track = next(t for t, s, *_ in samples if s is State.TRACK)
    hold_seen = any(s is State.HOLD for t, s, *_ in samples if t >= DROPOUT[0])
    recovered = next((t for t, s, *_ in samples if t >= DROPOUT[1] and s is State.TRACK), None)
    lines = [
        "Repository-independent numerical smoke test (point-mass model, logic only).",
        "Not a Gazebo, PX4 or official evaluation result.",
        f"final state: {fsm.state.value}; aborted: {fsm.aborted}; armed at end: {armed}",
        f"acquisition (first TRACK): {first_track:.1f} s",
        f"UGV pose dropout: {DROPOUT[0]:.1f}-{DROPOUT[1]:.1f} s; HOLD entered: {hold_seen}; "
        f"back in TRACK at {recovered:.1f} s ({recovered - DROPOUT[1]:.1f} s after poses resumed)",
        f"TRACK horizontal distance: mean {sum(track) / len(track):.2f} m, max {max(track):.2f} m, "
        f"{sum(d <= 2.0 for d in track)}/{len(track)} ticks within 2 m",
        f"final horizontal landing distance UAV-UGV: {horizontal_distance(uav[:2], ugv):.2f} m "
        f"(pass band {fsm.p.min_land_clearance}-{fsm.p.land_max_dist} m)",
        "state transitions:",
        *[f"  {c}" for c in transitions],
    ]
    with open(os.path.join(out_dir, "smoke_mission_summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    return fsm


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
