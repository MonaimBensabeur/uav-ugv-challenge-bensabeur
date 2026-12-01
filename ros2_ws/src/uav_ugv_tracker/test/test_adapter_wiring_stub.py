"""Wiring test of ros2_adapter/tracker_node.py with STUB rclpy/px4_msgs
modules. It checks only that the adapter moves data correctly between the
FSM and message objects. It says nothing about real ROS 2 or PX4 behaviour.
"""

import importlib
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Clock:
    t = 0.0

    def now(self):
        return types.SimpleNamespace(nanoseconds=int(_Clock.t * 1e9))


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m)


class _Node:
    def __init__(self, name):
        self.subs, self.pubs = {}, {}

    def declare_parameter(self, name, value):
        return types.SimpleNamespace(value=value)

    def get_clock(self):
        return _Clock()

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = _Pub()
        return self.pubs[topic]

    def create_timer(self, period, cb):
        return types.SimpleNamespace(cancel=lambda: None)

    def get_logger(self):
        return types.SimpleNamespace(info=lambda *_: None)


def _install_stubs():
    rclpy = types.ModuleType("rclpy")
    node = types.ModuleType("rclpy.node")
    node.Node = _Node
    rclpy.node = node
    px4 = types.ModuleType("px4_msgs")
    msg = types.ModuleType("px4_msgs.msg")
    for n in ("OffboardControlMode", "TrajectorySetpoint", "VehicleCommand",
              "VehicleLandDetected", "VehicleLocalPosition", "VehicleStatus"):
        setattr(msg, n, type(n, (_Msg,), {}))
    px4.msg = msg
    gm = types.ModuleType("geometry_msgs")
    gmm = types.ModuleType("geometry_msgs.msg")
    gmm.PoseStamped = type("PoseStamped", (_Msg,), {})
    gm.msg = gmm
    qos = types.ModuleType("rclpy.qos")
    for n in ("DurabilityPolicy", "HistoryPolicy", "ReliabilityPolicy"):
        setattr(qos, n, types.SimpleNamespace(BEST_EFFORT=0, RELIABLE=1, TRANSIENT_LOCAL=0,
                                              VOLATILE=1, KEEP_LAST=0))
    qos.QoSProfile = lambda **kw: kw
    sys.modules.update({"rclpy": rclpy, "rclpy.node": node, "rclpy.qos": qos,
                        "px4_msgs": px4, "px4_msgs.msg": msg,
                        "geometry_msgs": gm, "geometry_msgs.msg": gmm})


def _pose(t, x, y):
    stamp = types.SimpleNamespace(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))
    return _Msg(header=_Msg(stamp=stamp), pose=_Msg(position=_Msg(x=x, y=y)))


def test_adapter_moves_data_between_messages_and_fsm(tmp_path, monkeypatch):
    _install_stubs()
    monkeypatch.chdir(tmp_path)
    tn = importlib.import_module("uav_ugv_tracker.ros2_adapter.tracker_node")
    cfg = importlib.import_module("uav_ugv_tracker.ros2_adapter.interface_config")
    node = tn.TrackerNode()
    t = 0.0
    for i in range(40):                                   # 4 s on the ground, then airborne
        _Clock.t = t
        armed = i >= 15
        node.subs[cfg.TOPIC_UGV_POSE](_pose(t, 2.0, 1.0))
        node.subs[cfg.TOPIC_LOCAL_POSITION](_Msg(x=0.0, y=0.0, z=-5.0 if armed else 0.0,
                                                 xy_valid=True, z_valid=True))
        node.subs[cfg.TOPIC_VEHICLE_STATUS](_Msg(arming_state=2 if armed else 1,
                                                 nav_state=14 if armed else 4))
        node.subs[cfg.TOPIC_LAND_DETECTED](_Msg(landed=not armed))
        node.tick()
        t = round(t + 0.1, 6)
    node.shutdown()
    cmds = [m.command for m in node.pubs[cfg.TOPIC_COMMAND].sent]
    assert cmds[:2] == [176, 400]                          # OFFBOARD then ARM
    sp = node.pubs[cfg.TOPIC_TRAJECTORY].sent[-1].position
    assert sp == [1.0, 2.0, -5.0]                          # UGV (2,1) ENU -> NED, 5 m up
    assert node.fsm.state.value == "TRACK"
    assert len(node.pubs[cfg.TOPIC_OFFBOARD_MODE].sent) == 40   # heartbeat every tick
    lines = (tmp_path / "tracker_log.csv").read_text().splitlines()
    assert lines[0].startswith("t,state,horiz_dist_m") and len(lines) == 41
    for mod in ("rclpy", "rclpy.node", "rclpy.qos", "px4_msgs", "px4_msgs.msg",
                "geometry_msgs", "geometry_msgs.msg", "uav_ugv_tracker.ros2_adapter.tracker_node"):
        sys.modules.pop(mod, None)


def _run_px4_rates(tmp_path, land_gap, seconds):
    """Feed PX4-like rates: position every tick, status every 0.5 s, land detector every
    1.0 s, except one land-detector gap of `land_gap` s starting at t = 6 s (airborne)."""
    _install_stubs()
    tn = importlib.import_module("uav_ugv_tracker.ros2_adapter.tracker_node")
    cfg = importlib.import_module("uav_ugv_tracker.ros2_adapter.interface_config")
    node = tn.TrackerNode()
    t, streamed, last_land = 0.0, [], None
    for i in range(int(seconds * 10)):
        _Clock.t = t
        armed = i >= 15
        n_before = len(node.pubs[cfg.TOPIC_OFFBOARD_MODE].sent)
        node.subs[cfg.TOPIC_UGV_POSE](_pose(t, 2.0, 1.0))
        node.subs[cfg.TOPIC_LOCAL_POSITION](_Msg(x=0.0, y=0.0, z=-5.0 if armed else 0.0,
                                                 xy_valid=True, z_valid=True))
        if i % 5 == 0:
            node.subs[cfg.TOPIC_VEHICLE_STATUS](_Msg(arming_state=2 if armed else 1,
                                                     nav_state=14 if armed else 4))
        in_gap = 6.0 <= t < 6.0 + land_gap
        if not in_gap and (last_land is None or t - last_land >= 1.0 - 1e-6):
            node.subs[cfg.TOPIC_LAND_DETECTED](_Msg(landed=not armed))
            last_land = t
        node.tick()
        streamed.append(len(node.pubs[cfg.TOPIC_OFFBOARD_MODE].sent) > n_before)
        t = round(t + 0.1, 6)
    node.shutdown()
    for mod in ("rclpy", "rclpy.node", "rclpy.qos", "px4_msgs", "px4_msgs.msg",
                "geometry_msgs", "geometry_msgs.msg", "uav_ugv_tracker.ros2_adapter.tracker_node"):
        sys.modules.pop(mod, None)
    return node, streamed


def test_heartbeat_survives_px4_publish_rates_and_jitter(tmp_path, monkeypatch):
    # Regression (SITL finding): status ~2 Hz and land detector ~1 Hz with a 1.6 s
    # land-detector gap must not pause the mission or withhold the offboard stream.
    monkeypatch.chdir(tmp_path)
    node, streamed = _run_px4_rates(tmp_path, land_gap=1.6, seconds=10)
    assert all(streamed[16:])
    assert node.fsm.state.value == "TRACK"


def test_stale_px4_status_still_withholds_stream(tmp_path, monkeypatch):
    # Protection kept: land detector silent for 5 s while airborne -> status invalid after
    # 2.5 s, then after status_timeout (1 s) the stream is withheld so PX4's failsafe acts.
    monkeypatch.chdir(tmp_path)
    node, streamed = _run_px4_rates(tmp_path, land_gap=5.0, seconds=11)
    assert all(streamed[16:60])          # until 6 s + 2.5 s window + 1 s grace (~9.5 s)
    assert not any(streamed[96:110])     # withheld before the land detector returns at 11 s
