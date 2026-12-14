#!/usr/bin/env python3
"""Wheel speed limiter for the TurtleBot3 Burger.

The Dynamixel wheels reject any command that asks a wheel to go faster than
its velocity limit, and the robot keeps running the last command it accepted.
Driving and turning at the same time can push the outer wheel past that limit
even when linear and angular speeds are each within spec.

This node sits between the command sources (joystick teleop, Nav2) and the
robot. It works out both wheel speeds for every command and, if either is over
the limit, scales linear and angular down together. The robot follows the
same curve, just slower, and every command it receives is one it can run.

    /cmd_vel_raw (TwistStamped)  ->  [limiter]  ->  /cmd_vel (TwistStamped)
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class WheelSpeedLimiter(Node):
    def __init__(self):
        super().__init__('wheel_speed_limiter')

        self.declare_parameter('wheel_separation', 0.160)  # m, from burger.yaml
        self.declare_parameter('max_wheel_speed', 0.21)    # m/s per wheel
        self.declare_parameter('max_linear', 0.22)         # m/s
        self.declare_parameter('max_angular', 2.84)        # rad/s

        self.half_sep = self.get_parameter('wheel_separation').value / 2.0
        self.max_wheel = self.get_parameter('max_wheel_speed').value
        self.max_lin = self.get_parameter('max_linear').value
        self.max_ang = self.get_parameter('max_angular').value

        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            TwistStamped, 'cmd_vel_raw', self.callback, 10)

        self.get_logger().info(
            f'Wheel speed limiter: cmd_vel_raw -> cmd_vel, '
            f'max wheel speed {self.max_wheel:.2f} m/s')

    def callback(self, msg):
        v = max(-self.max_lin, min(self.max_lin, msg.twist.linear.x))
        w = max(-self.max_ang, min(self.max_ang, msg.twist.angular.z))

        left = v - w * self.half_sep
        right = v + w * self.half_sep
        fastest = max(abs(left), abs(right))

        if fastest > self.max_wheel:
            scale = self.max_wheel / fastest
            v *= scale
            w *= scale

        out = TwistStamped()
        out.header = msg.header
        out.twist.linear.x = v
        out.twist.angular.z = w
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = WheelSpeedLimiter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
