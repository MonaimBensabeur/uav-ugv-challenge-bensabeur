"""Generic freshness tracking for adapter inputs (vehicle status, land
detector, local position). The UGV pose has its own checks inside
mission_fsm.UgvEstimate; this class is for the PX4 topics.
"""

import math
from typing import Optional


class Freshness:
    """Remembers the last accepted stamp and arrival time of one topic.

    accept() rejects non-finite, duplicate, out-of-order, far-future and
    late (already stale on arrival) stamps. Stamps and `now` must share a
    clock; for PX4 microsecond stamps, pass the ROS arrival time as `stamp`
    until the time sync is verified. is_fresh() is judged on the arrival clock, so a publisher that
    repeats an old message keeps it stale.
    """

    def __init__(self, timeout: float, future_tolerance: float = 0.2):
        self.timeout = timeout
        self.future_tolerance = future_tolerance
        self.last_stamp: Optional[float] = None
        self.last_arrival: Optional[float] = None

    def accept(self, stamp: float, now: float) -> bool:
        if not (math.isfinite(stamp) and math.isfinite(now)):
            return False
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return False
        if stamp > now + self.future_tolerance:
            return False
        if now - stamp > self.timeout:
            return False                     # arrived already stale: not fresh
        self.last_stamp = stamp
        self.last_arrival = now
        return True

    def age(self, now: float) -> float:
        return math.inf if self.last_arrival is None else now - self.last_arrival

    def is_fresh(self, now: float) -> bool:
        return self.age(now) <= self.timeout
