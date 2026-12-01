"""Scores a tracker CSV log against the four measures in the challenge brief.

The official harness and its thresholds were not published, so this is the
project's own scorer. It reads the CSV written by integration/csv_logger.py
and reports:

1. Tracking error: mean horizontal distance during TRACK.
2. Acquisition time: from the first fresh UGV pose to the first TRACK row
   within the tracking tolerance.
3. Dropout recovery: for each HOLD episode, from the moment the UGV pose is
   fresh again to the next TRACK row (brief: within 5 s).
4. Assist and land: the log ends in DONE (landed and disarmed), within
   1.5 m of the UGV, after passing through ASSIST.

Thresholds 1 and 2 are "set after calibration" in the brief; the defaults
here (mean 2.0 m, no acquisition limit) are this project's assumptions.

Usage: ros2 run uav_ugv_tracker evaluate_log tracker_log.csv
   or: python3 -m uav_ugv_tracker.evaluation tracker_log.csv
"""

import argparse
import csv
import sys
from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class Score:
    rows: int = 0
    track_rows: int = 0
    mean_track_error: Optional[float] = None
    max_track_error: Optional[float] = None
    acquisition_time: Optional[float] = None
    recoveries: List[float] = field(default_factory=list)
    unrecovered_holds: int = 0
    visited_assist: bool = False
    final_state: str = ""
    final_distance: Optional[float] = None
    checks: dict = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        return bool(self.checks) and all(self.checks.values())


def _num(v: str) -> Optional[float]:
    return float(v) if v not in ("", None) else None


def score_rows(rows: List[dict], tolerance: float = 2.0, max_mean: float = 2.0,
               max_recovery: float = 5.0, land_radius: float = 1.5) -> Score:
    s = Score(rows=len(rows))
    if not rows:
        s.checks["log not empty"] = False
        return s

    track = [_num(r["horiz_dist_m"]) for r in rows
             if r["state"] == "TRACK" and _num(r["horiz_dist_m"]) is not None]
    s.track_rows = len(track)
    if track:
        s.mean_track_error = sum(track) / len(track)
        s.max_track_error = max(track)

    first_seen = next((float(r["t"]) for r in rows if r["ugv_fresh"] == "1"), None)
    first_hold = next((float(r["t"]) for r in rows if r["state"] == "TRACK"
                       and _num(r["horiz_dist_m"]) is not None
                       and _num(r["horiz_dist_m"]) <= tolerance), None)
    if first_seen is not None and first_hold is not None:
        s.acquisition_time = first_hold - first_seen

    # dropout recovery: HOLD entry -> UGV fresh again -> TRACK
    in_hold, fresh_again = False, None
    for r in rows:
        t, st = float(r["t"]), r["state"]
        if st == "HOLD" and not in_hold:
            in_hold, fresh_again = True, None
        if in_hold:
            if fresh_again is None and r["ugv_fresh"] == "1":
                fresh_again = t
            if st == "TRACK":
                s.recoveries.append(t - (fresh_again if fresh_again is not None else t))
                in_hold = False
            elif st not in ("HOLD", "TRACK"):
                if st != "SEARCH":       # left HOLD for something other than search/track
                    s.unrecovered_holds += 1
                    in_hold = False
    if in_hold:
        s.unrecovered_holds += 1

    s.visited_assist = any(r["state"] == "ASSIST" for r in rows)
    s.final_state = rows[-1]["state"]
    last_dist = next((_num(r["horiz_dist_m"]) for r in reversed(rows)
                      if _num(r["horiz_dist_m"]) is not None), None)
    s.final_distance = last_dist

    s.checks["mean tracking error <= %.1f m" % max_mean] = (
        s.mean_track_error is not None and s.mean_track_error <= max_mean)
    s.checks["acquired (within %.1f m in TRACK)" % tolerance] = s.acquisition_time is not None
    s.checks["every dropout recovered within %.0f s" % max_recovery] = (
        s.unrecovered_holds == 0 and all(x <= max_recovery for x in s.recoveries))
    s.checks["ASSIST reached"] = s.visited_assist
    s.checks["ends DONE (landed, disarmed)"] = s.final_state == "DONE"
    s.checks["final distance <= %.1f m" % land_radius] = (
        s.final_distance is not None and s.final_distance <= land_radius)
    return s


def score_file(path: str, **kw) -> Score:
    with open(path, newline="") as f:
        return score_rows(list(csv.DictReader(f)), **kw)


def report(s: Score) -> str:
    def f(v, unit):
        return "n/a" if v is None else f"{v:.2f} {unit}"
    lines = [
        f"rows: {s.rows} (TRACK rows with distance: {s.track_rows})",
        f"tracking error during TRACK: mean {f(s.mean_track_error, 'm')}, "
        f"max {f(s.max_track_error, 'm')}",
        f"acquisition time: {f(s.acquisition_time, 's')}",
        f"dropout recoveries: {['%.2f s' % x for x in s.recoveries]}, "
        f"unrecovered: {s.unrecovered_holds}",
        f"final state: {s.final_state}, final distance: {f(s.final_distance, 'm')}",
        "",
    ]
    lines += [f"[{'PASS' if ok else 'FAIL'}] {name}" for name, ok in s.checks.items()]
    lines.append(f"\nOVERALL: {'PASS' if s.passed else 'FAIL'} (project scorer, not the official harness)")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("csv")
    ap.add_argument("--tolerance", type=float, default=2.0)
    ap.add_argument("--max-mean", type=float, default=2.0)
    ap.add_argument("--max-recovery", type=float, default=5.0)
    ap.add_argument("--land-radius", type=float, default=1.5)
    a = ap.parse_args(argv)
    s = score_file(a.csv, tolerance=a.tolerance, max_mean=a.max_mean,
                   max_recovery=a.max_recovery, land_radius=a.land_radius)
    print(report(s))
    return 0 if s.passed else 1


if __name__ == "__main__":
    sys.exit(main())
