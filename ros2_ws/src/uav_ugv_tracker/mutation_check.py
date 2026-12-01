"""Planted-bug check for mission_fsm.py.

Each mutant is one deliberate bug, applied by exact string replacement to a
copy of mission_fsm.py in a temporary directory. The test suite runs
against the copy; a mutant is "caught" when at least one test fails. The
original file is never modified.

Run from ros2_ws/src/uav_ugv_tracker/:  python3 mutation_check.py
"""

import pathlib
import shutil
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
SRC = (HERE / "uav_ugv_tracker" / "mission_fsm.py").read_text()

MUTANTS = [
    ("stale check made stricter",
     "return self.age(now) <= self.p.stale_timeout",
     "return self.age(now) <= 0.5 * self.p.stale_timeout"),
    ("has-moved guard removed",
     "if self.ugv.has_moved and self.ugv.is_stopped():",
     "if self.ugv.is_stopped():"),
    ("late pose accepted",
     "if now - stamp > p.stale_timeout:\n            return False",
     "if False:\n            return False"),
    ("altitude sign flipped",
     "    return (ugv_xy[0], ugv_xy[1], altitude)",
     "    return (ugv_xy[0], ugv_xy[1], -altitude)"),
    ("x/y swapped in TRACK",
     "    return (ugv_xy[0], ugv_xy[1], altitude)",
     "    return (ugv_xy[1], ugv_xy[0], altitude)"),
    ("no smoothing reset after a gap",
     "if restart or self.smoothed is None:",
     "if self.smoothed is None:"),
    ("stop confirmation removed",
     "elif inp.now - self._stopped_since >= self.p.stop_confirm:",
     "elif True:"),
    ("stop threshold loosened",
     "return v is not None and v < self.p.stop_speed",
     "return v is not None and v < 3 * self.p.stop_speed"),
    ("no stream warm-up",
     "        if warm >= 0:",
     "        if True:"),
    ("ARM before OFFBOARD",
     "            if not inp.offboard:\n                requests.append(Request.OFFBOARD)\n"
     "            if not inp.armed:\n                requests.append(Request.ARM)",
     "            if not inp.armed:\n                requests.append(Request.ARM)\n"
     "            if not inp.offboard:\n                requests.append(Request.OFFBOARD)"),
    ("takeoff ignores offboard",
     "        if inp.armed and inp.offboard:",
     "        if inp.armed:"),
    ("HOLD climbs back to track altitude",
     "self._hold_z = max(inp.uav[2], self.p.assist_alt)",
     "self._hold_z = self.p.track_alt"),
    ("LAND cannot abort when the UGV drives off",
     "            drove_off = v is not None and v > self.p.resume_speed\n            if (inp.ugv_goal_reached is False",
     "            drove_off = False\n            if (inp.ugv_goal_reached is False"),
    ("position loss never lands",
     "            if (not inp.landed and lost\n",
     "            if (False and not inp.landed and lost\n"),
    ("position loss lands instantly",
     "lost = (self._last_uav_t is not None\n"
     "                    and inp.now - self._last_uav_t > self.p.uav_pos_timeout)",
     "lost = self._last_uav_t is not None"),
    ("landing-safety check removed",
     "return self.p.min_land_clearance <= d <= self.p.land_max_dist",
     "return True"),
    ("landing ignores UGV heading",
     "    bearing = 0.0 if heading is None else heading + math.radians(bearing_deg)",
     "    bearing = 0.0"),
    ("parameter validation disabled",
     "        self.p.validate()\n",
     ""),
    ("timeout lands even when unsafe",
     "                if safe:\n                    self._land_requested = True        # close enough and clear",
     "                if True:\n                    self._land_requested = True        # close enough and clear"),
    ("no re-aim when the UGV shifts",
     "self._anchor = self._landing_point()   # UGV shifted: re-aim",
     "pass"),
    ("descent timeout never flagged",
     "self.land_descent_timed_out = True",
     "pass"),
    # revision 4 hardening
    ("NaN/inf UGV pose accepted",
     "        if not _finite(stamp, x, y, now):\n            return False",
     "        if False:\n            return False"),
    ("stale UGV allowed to authorise landing",
     "            if not self.ugv.is_fresh(inp.now):\n                # Never authorise",
     "            if False:\n                # Never authorise"),
    ("blind re-arm after disarm",
     "        if self._armed_seen and not inp.armed and not committed:",
     "        if False:"),
    ("re-enter offboard after loss",
     "        if self._offboard_seen and not inp.offboard and not committed:",
     "        if False:"),
    ("mode confirmation never times out",
     "        if waited > self.p.mode_timeout:",
     "        if False:"),
    ("ground wait counts against mode timeout",
     "        waited = inp.now - max(self.entered_at, self._first_tick + self.p.stream_warmup)",
     "        waited = warm"),
    ("goal withdrawal ignored in LAND",
     "            if (inp.ugv_goal_reached is False\n                    or (inp.ugv_goal_reached is None and drove_off)):",
     "            if (inp.ugv_goal_reached is None and drove_off):"),
    ("abort reported as DONE",
     '            self._abort("disarmed")\n            self._enter(State.ABORTED, inp)',
     '            self._abort("disarmed")\n            self._enter(State.DONE, inp)'),
    ("stream kept during PX4 landing",
     "            sp = None                        # PX4 owns the descent: stop the stream",
     "            pass"),
    ("heartbeat dropped on brief position gap",
     "                return Output(self.state, self._last_sp)\n            return Output(self.state, None)\n        self._last_uav_t",
     "                return Output(self.state, None)\n            return Output(self.state, None)\n        self._last_uav_t"),
    ("takeoff never times out",
     "            if inp.now - self._confirmed_at > self.p.takeoff_timeout:",
     "            if False:"),
    ("old UAV position counted as fresh",
     "                    or inp.now - stamp > self.p.uav_pos_timeout",
     "                    or False"),
    ("UAV validity flag ignored",
     "            if (not inp.uav_valid or not _finite(*uav)",
     "            if (not _finite(*uav)"),
    ("invalid status not frozen",
     "        if not inp.status_valid:",
     "        if False:"),
    ("explicit goal signal ignored",
     "        if inp.ugv_goal_reached is not None:\n            if inp.ugv_goal_reached:",
     "        if False:\n            if inp.ugv_goal_reached:"),
]


def run(source: str) -> bool:
    """True if the test suite passes against this source."""
    with tempfile.TemporaryDirectory() as tmp:
        tmp = pathlib.Path(tmp)
        for d in ("test", "uav_ugv_tracker"):
            shutil.copytree(HERE / d, tmp / d, ignore=shutil.ignore_patterns("__pycache__"))
        (tmp / "uav_ugv_tracker" / "mission_fsm.py").write_text(source)
        shutil.copy(HERE / "smoke_mission.py", tmp / "smoke_mission.py")
        # The strict-xfail tests document known requirement conflicts. They
        # are deselected here so a mutant cannot count as "caught" just
        # because it flips one of them to XPASS.
        r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", "-p", "no:cacheprovider",
                            "-m", "not xfail"],
                           cwd=tmp, capture_output=True, text=True)
        return r.returncode == 0


def main() -> int:
    if not run(SRC):
        print("baseline: tests FAIL on the unmodified source; fix that first")
        return 2
    print("baseline: tests pass on the unmodified source")
    caught = 0
    for name, old, new in MUTANTS:
        if SRC.count(old) != 1:
            print(f"  [SETUP ERROR] {name}: pattern found {SRC.count(old)} times")
            continue
        ok = run(SRC.replace(old, new))
        caught += not ok
        print(f"  [{'caught' if not ok else 'MISSED'}] {name}")
    print(f"{caught}/{len(MUTANTS)} planted bugs caught")
    return 0 if caught == len(MUTANTS) else 1


if __name__ == "__main__":
    sys.exit(main())
