"""Strict 2 m envelope sweep for the mission FSM (logic only).

Sweeps the strict 2 m tracking limit using
the point-mass simulation from the test suite: UGV speed against blackout
length, worst case over seeds 0-4, 0.2 m pose noise. Also sweeps the
blackout boundary at 1 m/s and the takeoff offset.

Run from ros2_ws/src/uav_ugv_tracker/:  python3 strict_envelope.py
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "test"))

from test_mission_fsm import simulate, track_errors  # noqa: E402

SEEDS = range(5)


def worst(**kw):
    return max(max(track_errors(simulate(seed=s, **kw)[1])) for s in SEEDS)


def main():
    print("UGV speed | blackout | max TRACK error over seeds 0-4 | strict <= 2 m")
    for v in (0.5, 1.0, 1.5, 2.0):
        for d in (None, 1.5, 2.5):
            drops = [] if d is None else [(25.0, 25.0 + d)]
            e = worst(speed=v, dropouts=drops)
            print(f"  {v:.1f} m/s | {'none' if d is None else f'{d} s':>5} | {e:5.2f} m | "
                  f"{'pass' if e <= 2.0 else 'FAIL'}")
    print("\nBlackout boundary at 1.0 m/s (seed 7, as in the tests):")
    for d in (1.9, 2.0, 2.1, 2.2, 2.3):
        e = max(track_errors(simulate(dropouts=[(25.0, 25.0 + d)])[1]))
        print(f"  {d:.1f} s -> max {e:.3f} m {'pass' if e <= 2.0 else 'FAIL'}")
    print("\nTakeoff offset from the UGV (seed 7, no blackout):")
    for off in (2.0, 2.3, 2.5, 3.0):
        e = track_errors(simulate(uav_start=(off, 0.0))[1])
        print(f"  {off:.1f} m -> first TRACK tick {e[0]:.3f} m, max {max(e):.3f} m "
              f"{'pass' if max(e) <= 2.0 else 'FAIL'}")


if __name__ == "__main__":
    main()
