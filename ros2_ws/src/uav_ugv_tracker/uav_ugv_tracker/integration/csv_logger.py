"""CSV logger for the tracking metric: one row per control tick (10 Hz).

The challenge repository publishes no harness schema, so this schema is the
project's own; `evaluation.py` scores it. To match another harness, change
COLUMNS and row() only; nothing else depends on them.
"""

import csv
import math
from typing import Optional, Tuple

from uav_ugv_tracker.mission_fsm import Output, horizontal_distance

COLUMNS = ["t", "state", "horiz_dist_m", "uav_x", "uav_y", "uav_z",
           "ugv_x", "ugv_y", "ugv_fresh", "uav_valid", "abort_reason"]


def row(t: float, out: Output, uav: Optional[Tuple[float, float, float]],
        ugv_xy: Optional[Tuple[float, float]], ugv_fresh: bool, abort_reason: str = "") -> dict:
    """One CSV row. ENU metres, seconds. Unknown values are left empty."""
    dist = (horizontal_distance(uav[:2], ugv_xy)
            if uav is not None and ugv_xy is not None else None)

    def f(v):
        return "" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.3f}"

    return {
        "t": f"{t:.3f}", "state": out.state.value, "horiz_dist_m": f(dist),
        "uav_x": f(uav[0] if uav else None), "uav_y": f(uav[1] if uav else None),
        "uav_z": f(uav[2] if uav else None),
        "ugv_x": f(ugv_xy[0] if ugv_xy else None), "ugv_y": f(ugv_xy[1] if ugv_xy else None),
        "ugv_fresh": int(ugv_fresh), "uav_valid": int(uav is not None),
        "abort_reason": abort_reason,
    }


class CsvLogger:
    """Writes rows as they come and flushes each one, so a crash keeps the log."""

    def __init__(self, path: str):
        self._f = open(path, "w", newline="")
        self._w = csv.DictWriter(self._f, fieldnames=COLUMNS)
        self._w.writeheader()
        self.last_state = None

    def write(self, r: dict) -> Optional[str]:
        """Write a row; return a transition string when the state changed."""
        self._w.writerow(r)
        self._f.flush()
        change = None
        if r["state"] != self.last_state:
            change = f"{r['t']} s: {self.last_state} -> {r['state']}"
            self.last_state = r["state"]
        return change

    def close(self) -> None:
        if not self._f.closed:
            self._f.close()
