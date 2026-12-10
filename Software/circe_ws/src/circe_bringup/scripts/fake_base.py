#!/usr/bin/env python3
"""Stand-in for the motor driver + EKF: integrates /cmd_vel into odometry and TF.

    ros2 launch circe_bringup nav2_bench.launch.py

Nav2 load testing only (see nav2_bench.launch.py). Publishes what Nav2 reads from the
EKF: /odometry/filtered and odom -> base_link, at the EKF's 30 Hz. Never run it next to
the real EKF -- both would own odom -> base_link.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class FakeBase(Node):

    def __init__(self):
        super().__init__('fake_base')
        self.declare_parameter('rate', 30.0)            # localization_ekf.yaml frequency
        self.declare_parameter('cmd_timeout', 0.5)      # s without /cmd_vel -> stop

        g = lambda n: self.get_parameter(n).value       # noqa: E731
        self.cmd_timeout = float(g('cmd_timeout'))

        self.x = self.y = self.yaw = 0.0
        self.vx = self.wz = 0.0
        self.last_cmd = None
        self.last_t = None

        self.pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_timer(1.0 / float(g('rate')), self._step)
        self.get_logger().info('fake_base: /cmd_vel -> /odometry/filtered + odom TF')

    def _on_cmd(self, msg):
        # Diff drive: vy is dropped, as on the real base.
        self.vx, self.wz = msg.linear.x, msg.angular.z
        self.last_cmd = self.get_clock().now()

    def _step(self):
        now = self.get_clock().now()
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds * 1e-9 > self.cmd_timeout:
            self.vx = self.wz = 0.0

        if self.last_t is not None:
            dt = (now - self.last_t).nanoseconds * 1e-9
            self.yaw += self.wz * dt
            self.x += self.vx * math.cos(self.yaw) * dt
            self.y += self.vx * math.sin(self.yaw) * dt
        self.last_t = now

        stamp = now.to_msg()
        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.angular.z = self.wz
        self.pub.publish(msg)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = FakeBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
