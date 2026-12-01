"""Pure-Python model of the stand-in UGV: a waypoint route driven at constant
speed, with scheduled pose dropouts and Gaussian position noise.

No rclpy import, so it runs under pytest. ugv_sim_node.py wraps it in ROS 2.
Times are seconds since the node started.
"""

import math
import random
from typing import List, Sequence, Tuple

# Default scenario: ugv_sim_node parameters (overridable at launch).
DEFAULTS = {
    "waypoints": [2.0, 1.0, 12.0, 1.0, 12.0, 11.0, 2.0, 11.0],   # x, y pairs, ENU m
    "speed": 1.0,             # m/s
    "start_delay": 20.0,      # s parked at the first waypoint (UAV takes off meanwhile)
    "noise_std": 0.2,         # m, per axis
    "dropouts": [32.0, 2.0, 44.0, 1.5],   # start, duration pairs, s since node start
    "pose_delay": 0.0,        # s, stamp older than the measurement
    "rate_hz": 10.0,
    "frame_id": "map",
    "seed": 0,
}


def pairs(flat: Sequence[float]) -> List[Tuple[float, float]]:
    """[x1, y1, x2, y2, ...] -> [(x1, y1), (x2, y2), ...] (ROS parameters are flat lists)."""
    if len(flat) % 2:
        raise ValueError("need an even number of values")
    return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]


class UgvRoute:
    """Drives the waypoints in order at `speed`, after waiting `start_delay`
    at the first waypoint. Stops for good at the last one (the goal)."""

    def __init__(self, waypoints: Sequence[Tuple[float, float]], speed: float,
                 start_delay: float = 0.0):
        if len(waypoints) < 2 or speed <= 0:
            raise ValueError("need at least two waypoints and a positive speed")
        self.wp = [tuple(map(float, w)) for w in waypoints]
        self.speed = speed
        self.start_delay = start_delay
        self.legs = [math.dist(a, b) for a, b in zip(self.wp, self.wp[1:])]
        self.length = sum(self.legs)
        self.arrival_time = start_delay + self.length / speed

    def state(self, t: float) -> Tuple[float, float, float, bool]:
        """Return (x, y, yaw_enu, at_goal) at time t."""
        s = min(max(t - self.start_delay, 0.0) * self.speed, self.length)
        yaw = 0.0
        for (a, b), leg in zip(zip(self.wp, self.wp[1:]), self.legs):
            if leg == 0:
                continue
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            if s <= leg:
                f = s / leg
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw,
                        t >= self.arrival_time)
            s -= leg
        x, y = self.wp[-1]
        return (x, y, yaw, True)


class Dropouts:
    """Windows [start, start + duration) in which no pose is published."""

    def __init__(self, flat: Sequence[float] = ()):
        self.windows = [(s, s + d) for s, d in pairs(flat)]

    def active(self, t: float) -> bool:
        return any(a <= t < b for a, b in self.windows)


class NoisyGps:
    """Adds independent Gaussian noise (standard deviation `std`, metres) to x and y."""

    def __init__(self, std: float, seed: int = 0):
        self.std = std
        self.rng = random.Random(seed)

    def apply(self, x: float, y: float) -> Tuple[float, float]:
        if self.std <= 0:
            return x, y
        return x + self.rng.gauss(0.0, self.std), y + self.rng.gauss(0.0, self.std)
