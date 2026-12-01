"""Mission state machine for the UAV-UGV tracking challenge.

Pure-Python mission logic. The interface (Inputs/Output) is independent of
ROS; ros2_adapter/tracker_node.py feeds it and applies its outputs.

Conventions:
  * One world frame, ENU, metres: x = east, y = north, z = up (altitude > 0).
    The ROS node converts to and from PX4 NED at its boundary. Nothing in this
    file knows about NED.
  * Time is float seconds on the same clock as the UGV pose stamps
    (the ROS clock of the tracker node).
  * No ROS or PX4 imports. Everything here runs under plain pytest.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace
from enum import Enum
from typing import Deque, List, Optional, Tuple

Vec2 = Tuple[float, float]
Vec3 = Tuple[float, float, float]


class State(str, Enum):
    SEARCH = "SEARCH"
    TAKEOFF = "TAKEOFF"
    TRACK = "TRACK"
    HOLD = "HOLD"
    ASSIST = "ASSIST"
    LAND = "LAND"
    DONE = "DONE"          # success only: landed and disarmed after a normal landing
    ABORTED = "ABORTED"    # mission given up; see MissionFSM.abort_reason


class Request(str, Enum):
    """Vehicle commands the node should send to PX4 this tick."""
    OFFBOARD = "OFFBOARD"
    ARM = "ARM"
    LAND = "LAND"
    DISARM = "DISARM"


@dataclass
class Params:
    track_alt: float = 5.0          # m, hover altitude while tracking
    track_tolerance: float = 2.0    # m, horizontal tolerance from the brief
    alt_tolerance: float = 0.3      # m, "altitude reached" band
    stale_timeout: float = 1.0      # s, pose older than this is stale
    future_tolerance: float = 0.2   # s, reject stamps this far ahead of now
    hold_timeout: float = 3.0       # s, HOLD before switching to SEARCH
    ema_alpha: float = 0.5          # 1.0 disables smoothing
    search_step: float = 4.0        # m, expanding-square leg increment
    search_max_radius: float = 20.0 # m, restart the square beyond this
    search_reach: float = 1.0       # m, waypoint reached
    stop_window: float = 6.0        # s, history used to estimate UGV speed
    stop_min_samples: int = 10
    stop_speed: float = 0.1         # m/s, below this the UGV counts as stopped
    stop_confirm: float = 2.0       # s, must stay below stop_speed this long
    resume_speed: float = 0.3       # m/s, ASSIST -> TRACK only above this
    move_threshold: float = 2.0     # m, UGV must move this far before a stop counts
    stream_warmup: float = 1.0      # s of setpoint stream before OFFBOARD/ARM
    assist_alt: float = 2.0         # m, hover height over the UGV at the goal
    assist_time: float = 5.0        # s, hover this long before landing
    land_distance: float = 1.0      # m, landing point distance from the UGV
    land_bearing_deg: float = -90.0 # relative to UGV heading; -90 = its right side
    land_reach: float = 0.3         # m, reposition done before LAND command
    min_land_clearance: float = 0.7 # m, UAV centre to UGV centre at touchdown
    land_max_dist: float = 1.5      # m, harness pass radius
    land_reposition_timeout: float = 15.0  # s, then land where we are if safe
    land_descent_timeout: float = 30.0     # s after LAND request: flag it
    uav_pos_timeout: float = 1.0    # s airborne without a position: emergency land
    mode_timeout: float = 10.0      # s after warm-up for PX4 to confirm OFFBOARD and ARM
    takeoff_timeout: float = 30.0   # s from confirmation to reaching track_alt
    status_timeout: float = 1.0     # s of invalid vehicle status before dropping the stream

    def validate(self) -> None:
        """Reject parameter sets whose landing geometry cannot be safe."""
        if self.land_distance + self.land_reach > self.land_max_dist:
            raise ValueError("landing point plus reach tolerance exceeds the pass radius")
        if self.land_distance - self.land_reach < self.min_land_clearance:
            raise ValueError("landing point minus reach tolerance is inside the UGV clearance")
        if not 0 < self.ema_alpha <= 1:
            raise ValueError("ema_alpha must be in (0, 1]")
        if self.resume_speed <= self.stop_speed:
            raise ValueError("resume_speed must exceed stop_speed (hysteresis)")


@dataclass
class Inputs:
    now: float
    uav: Optional[Vec3]   # ENU position, None until PX4 reports one
    armed: bool = False
    offboard: bool = False
    landed: bool = True
    # Revision 4 additions. Defaults keep the old call signature working.
    uav_stamp: Optional[float] = None   # measurement time of `uav`; None = this tick
    uav_valid: bool = True              # PX4 validity flags (xy_valid and z_valid)
    status_valid: bool = True           # vehicle status / land detector fresh and parsed
    ugv_goal_reached: Optional[bool] = None   # explicit completion signal, if the repo has one


def _finite(*values) -> bool:
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


@dataclass
class Output:
    state: State
    setpoint: Optional[Vec3]
    # Ordered: PX4 wants the mode switch before arming.
    requests: List[Request] = field(default_factory=list)
    # True: the adapter publishes OffboardControlMode + this setpoint (the
    # heartbeat). False: it publishes nothing, so PX4 owns the vehicle.
    # Default: stream whenever there is a setpoint and the mission is active.
    stream: Optional[bool] = None

    def __post_init__(self):
        if self.stream is None:
            self.stream = (self.setpoint is not None
                           and self.state not in (State.DONE, State.ABORTED))


def horizontal_distance(a: Vec2, b: Vec2) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def track_setpoint(ugv_xy: Vec2, altitude: float) -> Vec3:
    """Simplest viable tracking: put the UAV straight above the UGV at a fixed
    altitude and let PX4's position controller fly there."""
    return (ugv_xy[0], ugv_xy[1], altitude)


def landing_offset(ugv_xy: Vec2, heading: Optional[float], distance: float,
                   bearing_deg: float) -> Vec2:
    """Point `distance` from the UGV at `bearing_deg` relative to its heading
    (ENU radians). Without a heading, use world +x (east)."""
    bearing = 0.0 if heading is None else heading + math.radians(bearing_deg)
    return (ugv_xy[0] + distance * math.cos(bearing),
            ugv_xy[1] + distance * math.sin(bearing))


def expanding_square(center: Vec2, step: float, max_radius: float) -> List[Vec2]:
    """Waypoints of an expanding square around center.

    Legs go E, N, W, S with lengths step, step, 2*step, 2*step, 3*step, ...
    The list ends once a corner would leave the max_radius box.
    """
    directions = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
    x, y = 0.0, 0.0
    points = [center]
    leg = 0
    while True:
        dx, dy = directions[leg % 4]
        length = step * (leg // 2 + 1)
        x, y = x + dx * length, y + dy * length
        if max(abs(x), abs(y)) > max_radius:
            return points
        points.append((center[0] + x, center[1] + y))
        leg += 1


class UgvEstimate:
    """Accepts or rejects UGV pose samples and keeps the small amount of
    history the state machine needs: smoothed position, a stop window and a
    has-moved flag."""

    def __init__(self, p: Params):
        self.p = p
        self.last_stamp: Optional[float] = None
        self.raw: Optional[Vec2] = None
        self.smoothed: Optional[Vec2] = None
        self.first: Optional[Vec2] = None
        self.has_moved = False
        self.heading: Optional[float] = None   # rad ENU, last clear motion direction
        self.window: Deque[Tuple[float, float, float]] = deque()

    def offer(self, stamp: float, x: float, y: float, now: float) -> bool:
        p = self.p
        if not _finite(stamp, x, y, now):
            return False                      # NaN/inf: never let it reach a setpoint
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return False                      # duplicate or out of order
        if stamp > now + p.future_tolerance:
            return False                      # clock problem, do not trust
        if now - stamp > p.stale_timeout:
            return False                      # arrived too late to act on

        gap = None if self.last_stamp is None else stamp - self.last_stamp
        restart = gap is None or gap > p.stale_timeout
        self.last_stamp = stamp
        self.raw = (x, y)

        if restart or self.smoothed is None:
            self.smoothed = (x, y)            # do not drag an old estimate in
            self.window.clear()
        else:
            a = p.ema_alpha
            sx, sy = self.smoothed
            self.smoothed = (sx + a * (x - sx), sy + a * (y - sy))

        if self.first is None:
            self.first = self.smoothed
        elif horizontal_distance(self.smoothed, self.first) > p.move_threshold:
            self.has_moved = True

        self.window.append((stamp, x, y))
        while self.window and stamp - self.window[0][0] > p.stop_window:
            self.window.popleft()
        self._update_heading()
        return True

    def _update_heading(self) -> None:
        motion = self._half_means()
        if motion is None:
            return
        (t1, x1, y1), (t2, x2, y2) = motion
        if horizontal_distance((x1, y1), (x2, y2)) / (t2 - t1) > self.p.resume_speed:
            self.heading = math.atan2(y2 - y1, x2 - x1)

    def age(self, now: float) -> float:
        return math.inf if self.last_stamp is None else now - self.last_stamp

    def is_fresh(self, now: float) -> bool:
        return self.age(now) <= self.p.stale_timeout

    def speed(self) -> Optional[float]:
        """UGV ground speed from the stop window, robust to position noise.

        Splits the window in two halves by time and divides the distance
        between the two half-means by the time between them. Averaging each
        half cuts the noise by sqrt(n/2). Returns None until the window
        holds enough history.
        """
        motion = self._half_means()
        if motion is None:
            return None
        (t1, x1, y1), (t2, x2, y2) = motion
        return horizontal_distance((x1, y1), (x2, y2)) / (t2 - t1)

    def _half_means(self):
        p = self.p
        w = self.window
        if len(w) < p.stop_min_samples or w[-1][0] - w[0][0] < 0.9 * p.stop_window:
            return None
        mid = (w[0][0] + w[-1][0]) / 2.0
        first = [s for s in w if s[0] < mid]
        second = [s for s in w if s[0] >= mid]
        if len(first) < 2 or len(second) < 2:
            return None

        def mean(samples):
            n = len(samples)
            return (sum(s[0] for s in samples) / n, sum(s[1] for s in samples) / n,
                    sum(s[2] for s in samples) / n)

        return mean(first), mean(second)

    def is_stopped(self) -> bool:
        v = self.speed()
        return v is not None and v < self.p.stop_speed

    def clear_window(self) -> None:
        self.window.clear()


class MissionFSM:
    def __init__(self, params: Optional[Params] = None):
        self.p = params or Params()
        self.p.validate()
        self.ugv = UgvEstimate(self.p)
        self.state = State.SEARCH
        self.entered_at = 0.0
        self.airborne = False
        self._anchor: Optional[Vec2] = None      # takeoff / hold / land point
        self._waypoints: List[Vec2] = []
        self._search_idx = 0
        self._assist_since: Optional[float] = None
        self._land_requested = False
        self._hold_z = 0.0
        self._stopped_since: Optional[float] = None
        self._first_tick: Optional[float] = None
        self._last_uav_t: Optional[float] = None
        self._land_requested_at: Optional[float] = None
        self._emergency = False
        self.aborted = False
        self.land_heading_known = False
        self.land_blocked = False           # timeout reached, spot not safe
        self.land_descent_timed_out = False
        self.abort_reason: Optional[str] = None
        self._armed_seen = False            # PX4 confirmed ARM at least once
        self._offboard_seen = False         # PX4 confirmed OFFBOARD at least once
        self._confirmed_at: Optional[float] = None
        self._last_sp: Optional[Vec3] = None
        self._status_bad_since: Optional[float] = None

    def status(self) -> dict:
        """Mission status for logs and the CSV: one place to read it from."""
        return {
            "state": self.state.value,
            "aborted": self.aborted,
            "abort_reason": self.abort_reason or "",
            "ugv_seen": self.ugv.last_stamp is not None,
            "land_blocked": self.land_blocked,
            "land_descent_timed_out": self.land_descent_timed_out,
        }

    # Called from the UGV pose subscription callback.
    def on_ugv_pose(self, stamp: float, x: float, y: float, now: float) -> bool:
        return self.ugv.offer(stamp, x, y, now)

    # Called once per control tick from the timer.
    def step(self, inp: Inputs) -> Output:
        out = self._step(inp)
        self._last_sp = out.setpoint
        return out

    def _sanitize(self, inp: Inputs) -> Inputs:
        """Turn an invalid, non-finite or stale UAV position into None."""
        uav = inp.uav
        if uav is not None:
            stamp = inp.now if inp.uav_stamp is None else inp.uav_stamp
            if (not inp.uav_valid or not _finite(*uav) or not _finite(stamp)
                    or inp.now - stamp > self.p.uav_pos_timeout
                    or stamp > inp.now + self.p.future_tolerance):
                uav = None
        return replace(inp, uav=uav)

    def _abort(self, reason: str) -> None:
        self.aborted = True
        if self.abort_reason is None:
            self.abort_reason = reason

    def _start_emergency(self, inp: Inputs, reason: str) -> Output:
        """Give the vehicle back to PX4: request its LAND mode, then DISARM."""
        self._abort(reason)
        self._emergency = True
        self.state = State.LAND
        self.entered_at = inp.now
        return self._emergency_land(inp)

    def _step(self, inp: Inputs) -> Output:
        if not _finite(inp.now):
            return Output(self.state, None)      # cannot reason about time
        # Invalid vehicle status: no transitions and no requests. Repeat the
        # last setpoint briefly, then send None so the adapter stops the
        # offboard stream and PX4's own offboard-loss failsafe acts.
        if not inp.status_valid:
            if self._status_bad_since is None:
                self._status_bad_since = inp.now
            if inp.now - self._status_bad_since <= self.p.status_timeout:
                return Output(self.state, self._last_sp)
            return Output(self.state, None)
        self._status_bad_since = None
        inp = self._sanitize(inp)

        if inp.uav is None:
            # No usable position. On the ground or briefly: send nothing new
            # (the adapter keeps the heartbeat). In the air for longer than
            # uav_pos_timeout: give up the mission and ask PX4 to land.
            lost = (self._last_uav_t is not None
                    and inp.now - self._last_uav_t > self.p.uav_pos_timeout)
            if (not inp.landed and lost
                    and self.state not in (State.DONE, State.ABORTED)
                    and not self._emergency):
                return self._start_emergency(inp, "uav position lost")
            if self._emergency:
                return self._emergency_land(inp)
            if not inp.landed and self._last_sp is not None and self._last_uav_t is not None:
                # Brief gap in the air: keep the heartbeat on the last setpoint.
                return Output(self.state, self._last_sp)
            return Output(self.state, None)
        self._last_uav_t = inp.now if inp.uav_stamp is None else inp.uav_stamp
        if self._emergency:
            return self._emergency_land(inp)
        if self._first_tick is None:
            self._first_tick = inp.now
        if self.state in (State.DONE, State.ABORTED):
            return self._do_done(inp)

        # Autopilot status. Never re-arm and never re-enter OFFBOARD once PX4
        # (failsafe, pilot, kill switch) has taken either away.
        committed = self.state is State.LAND and self._land_requested
        if inp.armed:
            self._armed_seen = True
        if inp.offboard:
            self._offboard_seen = True
        if self._armed_seen and not inp.armed and not committed:
            self._abort("disarmed")
            self._enter(State.ABORTED, inp)
            return self._do_done(inp)
        if self._offboard_seen and not inp.offboard and not committed:
            self._abort("offboard lost")
            self._enter(State.ABORTED, inp)
            return self._do_done(inp)

        handlers = {
            State.SEARCH: self._do_search,
            State.TAKEOFF: self._do_takeoff,
            State.TRACK: self._do_track,
            State.HOLD: self._do_hold,
            State.ASSIST: self._do_assist,
            State.LAND: self._do_land,
            State.DONE: self._do_done,
        }
        return handlers[self.state](inp)

    def _enter(self, state: State, inp: Inputs) -> None:
        self.state = state
        self.entered_at = inp.now
        uav_xy = (inp.uav[0], inp.uav[1])
        if state is State.TAKEOFF:
            self._anchor = uav_xy
        elif state is State.HOLD:
            self._anchor = uav_xy
            # Hold the current height (e.g. 2 m when coming from ASSIST),
            # never lower than the assist height.
            self._hold_z = max(inp.uav[2], self.p.assist_alt)
        elif state is State.SEARCH:
            center = self.ugv.smoothed or uav_xy
            self._waypoints = expanding_square(center, self.p.search_step,
                                            self.p.search_max_radius)
            self._search_idx = 0
        elif state is State.ASSIST:
            self._assist_since = None
        elif state is State.TRACK:
            self._stopped_since = None
        elif state is State.LAND:
            self._anchor = self._landing_point()
            self._land_requested = False
            self._land_requested_at = None

    def _time_in_state(self, inp: Inputs) -> float:
        return inp.now - self.entered_at

    def _landing_point(self) -> Vec2:
        """land_distance from the UGV, at land_bearing_deg from its heading.
        Without a known heading, fall back to world +x (east)."""
        self.land_heading_known = self.ugv.heading is not None
        return landing_offset(self.ugv.smoothed, self.ugv.heading,
                              self.p.land_distance, self.p.land_bearing_deg)

    def _landing_spot_safe(self, uav_xy: Vec2) -> bool:
        d = horizontal_distance(uav_xy, self.ugv.smoothed)
        return self.p.min_land_clearance <= d <= self.p.land_max_dist

    def _emergency_land(self, inp: Inputs) -> Output:
        """Position lost in the air: PX4 lands in place on its own estimator."""
        if inp.landed and not inp.armed:
            self.state = State.ABORTED
            return Output(State.ABORTED, None)
        if inp.landed:
            return Output(State.LAND, None, [Request.DISARM])
        return Output(State.LAND, None, [Request.LAND])

    # ---- states ---------------------------------------------------------

    def _do_search(self, inp: Inputs) -> Output:
        if self.ugv.is_fresh(inp.now):
            self._enter(State.TRACK if self.airborne else State.TAKEOFF, inp)
            return self.step(inp)
        if not self.airborne:
            return Output(State.SEARCH, inp.uav)    # wait on the ground
        target = self._waypoints[self._search_idx]
        if horizontal_distance(target, inp.uav[:2]) < self.p.search_reach:
            self._search_idx = (self._search_idx + 1) % len(self._waypoints)
            target = self._waypoints[self._search_idx]
        return Output(State.SEARCH, (target[0], target[1], self.p.track_alt))

    def _do_takeoff(self, inp: Inputs) -> Output:
        sp = (self._anchor[0], self._anchor[1], self.p.track_alt)
        if inp.armed and inp.offboard:
            if self._confirmed_at is None:
                self._confirmed_at = inp.now
            if inp.uav[2] >= self.p.track_alt - self.p.alt_tolerance:
                self.airborne = True
                self._enter(State.TRACK, inp)
                return self.step(inp)
            if inp.now - self._confirmed_at > self.p.takeoff_timeout:
                return self._start_emergency(inp, "takeoff timeout")
            return Output(State.TAKEOFF, sp)
        warm = inp.now - self._first_tick - self.p.stream_warmup
        waited = inp.now - max(self.entered_at, self._first_tick + self.p.stream_warmup)
        if waited > self.p.mode_timeout:
            self._abort("mode or arm not confirmed")
            self._enter(State.ABORTED, inp)
            return self._do_done(inp)
        requests = []
        if warm >= 0:
            if not inp.offboard:
                requests.append(Request.OFFBOARD)
            if not inp.armed:
                requests.append(Request.ARM)
        return Output(State.TAKEOFF, sp, requests)

    def _do_track(self, inp: Inputs) -> Output:
        if not self.ugv.is_fresh(inp.now):
            self.ugv.clear_window()
            self._enter(State.HOLD, inp)
            return self.step(inp)
        if inp.ugv_goal_reached is not None:
            if inp.ugv_goal_reached:                 # explicit signal wins
                self._enter(State.ASSIST, inp)
                return self.step(inp)
            self._stopped_since = None
        elif self.ugv.has_moved and self.ugv.is_stopped():
            if self._stopped_since is None:
                self._stopped_since = inp.now
            elif inp.now - self._stopped_since >= self.p.stop_confirm:
                self._enter(State.ASSIST, inp)
                return self.step(inp)
        else:
            self._stopped_since = None
        return Output(State.TRACK, track_setpoint(self.ugv.smoothed, self.p.track_alt))

    def _do_hold(self, inp: Inputs) -> Output:
        if self.ugv.is_fresh(inp.now):
            self._enter(State.TRACK, inp)
            return self.step(inp)
        if self._time_in_state(inp) > self.p.hold_timeout:
            self._enter(State.SEARCH, inp)
            return self.step(inp)
        return Output(State.HOLD, (self._anchor[0], self._anchor[1],
                                   self._hold_z))

    def _do_assist(self, inp: Inputs) -> Output:
        if not self.ugv.is_fresh(inp.now):
            self.ugv.clear_window()
            self._enter(State.HOLD, inp)
            return self.step(inp)
        v = self.ugv.speed()
        drove_off = v is not None and v > self.p.resume_speed
        if inp.ugv_goal_reached is False or (inp.ugv_goal_reached is None and drove_off):
            self._enter(State.TRACK, inp)           # UGV drove off again
            return self.step(inp)
        ux, uy = self.ugv.smoothed
        over = horizontal_distance((ux, uy), inp.uav[:2]) <= self.p.track_tolerance
        low = abs(inp.uav[2] - self.p.assist_alt) <= self.p.alt_tolerance
        if over and low:
            if self._assist_since is None:
                self._assist_since = inp.now
            elif inp.now - self._assist_since >= self.p.assist_time:
                self._enter(State.LAND, inp)
                return self.step(inp)
        else:
            self._assist_since = None
        return Output(State.ASSIST, (ux, uy, self.p.assist_alt))

    def _do_land(self, inp: Inputs) -> Output:
        requests = []
        uav_xy = (inp.uav[0], inp.uav[1])
        if not self._land_requested:
            if not self.ugv.is_fresh(inp.now):
                # Never authorise a descent on old UGV data: hold a fixed point
                # and re-qualify through TRACK and ASSIST when poses return.
                self.ugv.clear_window()
                self._enter(State.HOLD, inp)
                return self.step(inp)
            v = self.ugv.speed()
            drove_off = v is not None and v > self.p.resume_speed
            if (inp.ugv_goal_reached is False
                    or (inp.ugv_goal_reached is None and drove_off)):
                self._enter(State.TRACK, inp)       # goal withdrawn or UGV drove off
                return self.step(inp)
            at_spot = horizontal_distance(self._anchor, uav_xy) <= self.p.land_reach
            safe = self._landing_spot_safe(uav_xy)
            if at_spot and safe:
                self._land_requested = True
            elif at_spot:
                self._anchor = self._landing_point()   # UGV shifted: re-aim
            elif self._time_in_state(inp) > self.p.land_reposition_timeout:
                if safe:
                    self._land_requested = True        # close enough and clear
                else:
                    self.land_blocked = True           # hover; never land unsafe
            if self._land_requested:
                self._land_requested_at = inp.now
        sp = (self._anchor[0], self._anchor[1], self.p.assist_alt)
        if self._land_requested:
            sp = None                        # PX4 owns the descent: stop the stream
            if (not inp.landed and inp.now - self._land_requested_at
                    > self.p.land_descent_timeout):
                self.land_descent_timed_out = True
            if inp.landed and inp.armed:
                requests.append(Request.DISARM)
            elif inp.landed and not inp.armed:
                self._enter(State.DONE, inp)
                return self.step(inp)
            else:
                requests.append(Request.LAND)
        return Output(State.LAND, sp, requests)

    def _do_done(self, inp: Inputs) -> Output:
        """Terminal: no setpoint, no stream, no requests."""
        return Output(self.state, None)
