"""ROS 2 node: cmd_vel + steering mode in, per-wheel steer angles and speeds out."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

from .kinematics import SteeringMode, compute_wheel_commands, six_wheel_layout


class RoverSteeringNode(Node):
    """Subscribes:  cmd_vel (geometry_msgs/Twist), steering_mode (std_msgs/String)
    Publishes:   wheel_steer_angles (rad), wheel_speeds (m/s), both Float64MultiArray
                 in the order FL, ML, RL, FR, MR, RR.

    Safety behaviour:
      * If no cmd_vel arrives within ``cmd_timeout`` seconds, wheel speeds go to zero.
      * Changing steering mode zeroes the command until a fresh cmd_vel arrives,
        so the rover never re-steers all six wheels while moving.
    """

    def __init__(self):
        super().__init__("rover_steering")
        self.declare_parameter("mode", "ackermann")
        self.declare_parameter("axle_spacing", 0.30)
        self.declare_parameter("half_track", 0.25)
        self.declare_parameter("max_wheel_speed", 1.0)
        self.declare_parameter("cmd_timeout", 0.5)
        self.declare_parameter("publish_rate", 20.0)

        self.wheels = six_wheel_layout(
            self.get_parameter("axle_spacing").value,
            self.get_parameter("half_track").value,
        )
        self.max_wheel_speed = float(self.get_parameter("max_wheel_speed").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.mode = SteeringMode.parse(self.get_parameter("mode").value)

        self._twist = Twist()
        self._last_cmd_time = None  # rclpy.time.Time of last cmd_vel

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(String, "steering_mode", self._on_mode, 10)
        self._angles_pub = self.create_publisher(Float64MultiArray, "wheel_steer_angles", 10)
        self._speeds_pub = self.create_publisher(Float64MultiArray, "wheel_speeds", 10)
        period = 1.0 / float(self.get_parameter("publish_rate").value)
        self.create_timer(period, self._tick)

        self.get_logger().info(f"rover_steering started in '{self.mode.value}' mode")

    def _on_cmd_vel(self, msg: Twist):
        self._twist = msg
        self._last_cmd_time = self.get_clock().now()

    def _on_mode(self, msg: String):
        try:
            new_mode = SteeringMode.parse(msg.data)
        except ValueError as err:
            self.get_logger().warn(str(err))
            return
        if new_mode is not self.mode:
            self.mode = new_mode
            self._twist = Twist()          # stop before re-steering
            self._last_cmd_time = None
            self.get_logger().info(f"steering mode -> '{self.mode.value}' (command zeroed)")

    def _command_is_fresh(self) -> bool:
        if self._last_cmd_time is None:
            return False
        age = (self.get_clock().now() - self._last_cmd_time).nanoseconds * 1e-9
        return age <= self.cmd_timeout

    def _tick(self):
        t = self._twist if self._command_is_fresh() else Twist()
        cmds = compute_wheel_commands(
            self.wheels,
            self.mode,
            vx=t.linear.x,
            vy=t.linear.y,
            wz=t.angular.z,
            max_wheel_speed=self.max_wheel_speed,
        )
        angles, speeds = Float64MultiArray(), Float64MultiArray()
        angles.data = [c.steer_angle for c in cmds]
        speeds.data = [c.speed for c in cmds]
        self._angles_pub.publish(angles)
        self._speeds_pub.publish(speeds)


def main(args=None):
    rclpy.init(args=args)
    node = RoverSteeringNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
