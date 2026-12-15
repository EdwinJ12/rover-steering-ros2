"""ROS 2 node: simulated rover body. Wheel commands in, odometry + TF out.

Lets you watch the controller drive a (kinematic) rover in RViz without
hardware or Gazebo.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

from .kinematics import WheelCommand, six_wheel_layout
from .sim import RoverSim


class RoverSimNode(Node):
    """Subscribes: wheel_steer_angles, wheel_speeds (Float64MultiArray, order FL ML RL FR MR RR)
    Publishes:  odom (nav_msgs/Odometry) and the odom -> base_link transform."""

    def __init__(self):
        super().__init__("rover_sim")
        self.declare_parameter("axle_spacing", 0.30)
        self.declare_parameter("half_track", 0.25)
        self.declare_parameter("max_steer_rate", 1.5)
        self.declare_parameter("steer_first", True)
        self.declare_parameter("rate", 50.0)

        self.wheels = six_wheel_layout(
            self.get_parameter("axle_spacing").value,
            self.get_parameter("half_track").value,
        )
        self.sim = RoverSim(
            self.wheels,
            max_steer_rate=float(self.get_parameter("max_steer_rate").value),
            steer_first=bool(self.get_parameter("steer_first").value),
        )
        n = len(self.wheels)
        self._angles = [0.0] * n
        self._speeds = [0.0] * n
        self._dt = 1.0 / float(self.get_parameter("rate").value)

        self.create_subscription(Float64MultiArray, "wheel_steer_angles", self._on_angles, 10)
        self.create_subscription(Float64MultiArray, "wheel_speeds", self._on_speeds, 10)
        self._odom_pub = self.create_publisher(Odometry, "odom", 10)
        self._tf = TransformBroadcaster(self)
        self.create_timer(self._dt, self._tick)
        self.get_logger().info("rover_sim started")

    def _on_angles(self, msg):
        if len(msg.data) == len(self._angles):
            self._angles = list(msg.data)

    def _on_speeds(self, msg):
        if len(msg.data) == len(self._speeds):
            self._speeds = list(msg.data)

    def _tick(self):
        commands = [
            WheelCommand(w.name, a, s)
            for w, a, s in zip(self.wheels, self._angles, self._speeds)
        ]
        r = self.sim.step(commands, self._dt)
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.sim.theta / 2.0), math.cos(self.sim.theta / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.sim.x
        odom.pose.pose.position.y = self.sim.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = r.vx
        odom.twist.twist.linear.y = r.vy
        odom.twist.twist.angular.z = r.wz
        self._odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = self.sim.x
        tf.transform.translation.y = self.sim.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self._tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = RoverSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
