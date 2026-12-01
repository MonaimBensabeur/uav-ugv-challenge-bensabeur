"""Stand-in UGV node: publishes geometry_msgs/PoseStamped on /ugv/pose.

The challenge repository does not ship its UGV, so this node plays the part
the brief describes: a ground robot driving a waypoint route whose pose
signal is noisy and drops out for short periods. It is a kinematic model
only; nothing is spawned in Gazebo.

Pose: ENU metres in PX4's local frame (origin = the UAV spawn point).
header.stamp = measurement time on the ROS clock, minus `pose_delay`, so a
delayed GPS can be tested ("what if the pose is 300 ms late?").
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from uav_ugv_tracker.ros2_adapter import interface_config as cfg
from uav_ugv_tracker.sim.ugv_route import DEFAULTS, Dropouts, NoisyGps, UgvRoute, pairs


class UgvSimNode(Node):
    def __init__(self):
        super().__init__("ugv_sim")
        p = {k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()}
        topic = self.declare_parameter("ugv_pose_topic", cfg.TOPIC_UGV_POSE).value
        self.route = UgvRoute(pairs(p["waypoints"]), p["speed"], p["start_delay"])
        self.dropouts = Dropouts(p["dropouts"])
        self.gps = NoisyGps(p["noise_std"], int(p["seed"]))
        self.delay = float(p["pose_delay"])
        self.frame_id = p["frame_id"]
        self.pub = self.create_publisher(PoseStamped, topic, cfg.make_qos(cfg.UGV_QOS))
        self.t0 = self.now()
        self.at_goal_logged = False
        self.create_timer(1.0 / p["rate_hz"], self.tick)
        self.get_logger().info(
            f"route {self.route.length:.1f} m, goal reached at t={self.route.arrival_time:.1f} s, "
            f"dropouts {self.dropouts.windows}, publishing on {topic}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        t = self.now() - self.t0
        x, y, yaw, at_goal = self.route.state(t)
        if at_goal and not self.at_goal_logged:
            self.get_logger().info(f"t={t:.1f} s: UGV at goal ({x:.1f}, {y:.1f}), stopped")
            self.at_goal_logged = True
        if self.dropouts.active(t):
            return                                   # dropout: publish nothing
        nx, ny = self.gps.apply(x, y)
        msg = PoseStamped()
        stamp_ns = self.get_clock().now().nanoseconds - int(self.delay * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = nx, ny, 0.0
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = UgvSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
