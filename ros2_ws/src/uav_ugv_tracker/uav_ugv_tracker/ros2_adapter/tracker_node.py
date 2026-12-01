"""UAV-UGV tracker node (rclpy).

All mission logic is in mission_fsm.py (tested without ROS). This node only
moves data: subscriptions -> VehicleSnapshot / fsm.on_ugv_pose, a 10 Hz
timer -> fsm.step -> heartbeat, setpoint, commands, CSV. Interface names and
QoS are in interface_config.py; topic names can be overridden by parameters.
"""

import math

import rclpy
from rclpy.node import Node
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)

from uav_ugv_tracker.integration.adapter_contract import (VEHICLE_CMD_NAV_LAND, RateLimiter,
                                                          VehicleSnapshot, build_inputs,
                                                          requests_to_commands)
from uav_ugv_tracker.integration.csv_logger import CsvLogger, row
from uav_ugv_tracker.integration.frames import enu_to_ned
from uav_ugv_tracker.integration.freshness import Freshness
from uav_ugv_tracker.mission_fsm import MissionFSM, Params
from uav_ugv_tracker.ros2_adapter import interface_config as cfg

PARAMS = {  # launch parameter -> mission_fsm.Params field (same names)
    "track_alt": 5.0, "track_tolerance": 2.0, "stale_timeout": 1.0,
    "assist_alt": 2.0, "assist_time": 5.0, "stop_speed": 0.1, "stop_confirm": 2.0,
    "land_distance": 1.0, "land_max_dist": 1.5,
}


class TrackerNode(Node):
    def __init__(self):
        super().__init__("uav_ugv_tracker")
        values = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        rate_hz = self.declare_parameter("rate_hz", 10.0).value
        csv_path = self.declare_parameter("csv_path", "tracker_log.csv").value
        topic = {name: self.declare_parameter(name, default).value for name, default in (
            ("ugv_pose_topic", cfg.TOPIC_UGV_POSE),
            ("local_position_topic", cfg.TOPIC_LOCAL_POSITION),
            ("vehicle_status_topic", cfg.TOPIC_VEHICLE_STATUS),
            ("land_detected_topic", cfg.TOPIC_LAND_DETECTED))}

        self.fsm = MissionFSM(Params(**values))
        self.snap = VehicleSnapshot()
        self.status_fresh = Freshness(timeout=1.5)   # PX4 publishes vehicle_status_v1 at ~2 Hz
        self.land_fresh = Freshness(timeout=2.5)     # PX4 publishes vehicle_land_detected at ~1 Hz
        self.goal = None
        self.limiter = RateLimiter(1.0)
        self.csv = CsvLogger(csv_path)

        out_qos, in_qos = cfg.make_qos(cfg.PX4_OUT_QOS), cfg.make_qos(cfg.PX4_IN_QOS)
        self.create_subscription(cfg.ugv_message_type(), topic["ugv_pose_topic"], self.on_ugv,
                                 cfg.make_qos(cfg.UGV_QOS))
        self.create_subscription(VehicleLocalPosition, topic["local_position_topic"],
                                 self.on_position, out_qos)
        self.create_subscription(VehicleStatus, topic["vehicle_status_topic"], self.on_status,
                                 out_qos)
        self.create_subscription(VehicleLandDetected, topic["land_detected_topic"], self.on_land,
                                 out_qos)
        self.get_logger().info(f"topics: {topic}")
        self.pub_mode = self.create_publisher(OffboardControlMode, cfg.TOPIC_OFFBOARD_MODE, in_qos)
        self.pub_sp = self.create_publisher(TrajectorySetpoint, cfg.TOPIC_TRAJECTORY, in_qos)
        self.pub_cmd = self.create_publisher(VehicleCommand, cfg.TOPIC_COMMAND, in_qos)
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)   # non-blocking, 10 Hz

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9     # sim time with use_sim_time

    # ---- callbacks: copy data only, never block -----------------------------
    def on_ugv(self, msg):
        stamp, x, y = cfg.ugv_xy_stamp(msg)
        self.fsm.on_ugv_pose(stamp, x, y, now=self.now())

    def on_position(self, msg):
        self.snap.position_ned = (msg.x, msg.y, msg.z)
        self.snap.xy_valid, self.snap.z_valid = bool(msg.xy_valid), bool(msg.z_valid)
        self.snap.position_arrival = self.now()      # arrival time until clock sync is verified

    def on_status(self, msg):
        now = self.now()
        self.snap.armed = msg.arming_state == cfg.ARMING_STATE_ARMED
        self.snap.offboard = msg.nav_state == cfg.NAV_STATE_OFFBOARD
        self.status_fresh.accept(now, now)

    def on_land(self, msg):
        now = self.now()
        self.snap.landed = bool(msg.landed)
        self.land_fresh.accept(now, now)

    # ---- 10 Hz control tick -------------------------------------------------
    def tick(self):
        now = self.now()
        inp = build_inputs(now, self.snap, self.status_fresh, self.land_fresh, self.goal)
        out = self.fsm.step(inp)
        ts = cfg.px4_timestamp_us(self)
        if out.stream:
            mode = OffboardControlMode()
            mode.timestamp, mode.position = ts, True
            mode.velocity = mode.acceleration = mode.attitude = mode.body_rate = False
            self.pub_mode.publish(mode)
            sp = TrajectorySetpoint()
            sp.timestamp = ts
            sp.position = [float(v) for v in enu_to_ned(out.setpoint)]
            sp.velocity = sp.acceleration = [math.nan] * 3
            sp.yaw = math.nan                      # keep current heading
            self.pub_sp.publish(sp)
        for c in requests_to_commands([r for r in out.requests if self.limiter.allow(r, now)]):
            cmd = VehicleCommand()
            cmd.timestamp, cmd.command = ts, c.command
            cmd.param1, cmd.param2 = c.param1, c.param2
            if c.command == VEHICLE_CMD_NAV_LAND:
                cmd.param5 = cmd.param6 = cmd.param7 = math.nan   # land where it is
            cmd.target_system, cmd.target_component = cfg.TARGET_SYSTEM, cfg.TARGET_COMPONENT
            cmd.source_system = cmd.source_component = 1
            cmd.from_external = True
            self.pub_cmd.publish(cmd)
            self.get_logger().info(f"command {c.command} p1={c.param1} p2={c.param2}")
        uav = inp.uav
        change = self.csv.write(row(now, out, uav, self.fsm.ugv.smoothed,
                                    self.fsm.ugv.is_fresh(now), self.fsm.abort_reason or ""))
        if change:
            self.get_logger().info(f"state {change}")

    def shutdown(self):
        self.timer.cancel()
        self.csv.close()


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
