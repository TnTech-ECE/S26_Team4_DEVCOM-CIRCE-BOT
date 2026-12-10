#!/usr/bin/env python3
"""Pass a lidar scan on to SLAM only when it has enough real returns.

    /scan_filtered -> scan_gate -> /scan_slam -> slam_toolbox

Why (field run 2026-12-02, bags circe_0030/0032, outdoors on grass): the A1 sees nothing in
its rear 200 deg (mast and spool, every bag since 11-21), and the front 120 deg that is left
only hit a few posts and legs: a median of 16 returns per scan, often 0. slam_toolbox still
scan-matched every one. With so few points any heading within the search window fits about
as well, so each match moved map -> odom by up to 5-8 deg and 0.3 m: the map drifted and
smeared in RViz while the odometry (wheel speed + gyro heading) was fine.

A scan with fewer than `min_beams` returns between range_min and `max_range` is passed on
BLANKED (every range inf), not dropped. slam_toolbox stamps map -> odom with the latest
scan's stamp, so dropping scans froze that stamp and TF lookups at "now" would fail (seen in
the offline replay). A blank scan keeps the stamp moving but gives the matcher nothing to
fit, so map -> odom stays put and the rover runs on odometry until the lidar sees enough
again. The first `pass_first` scans always go through unchanged. A count of blanked scans
is logged every `report_s` seconds.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def count_returns(msg, max_range):
    lo = max(msg.range_min, 0.0)
    hi = min(msg.range_max, max_range) if max_range > 0.0 else msg.range_max
    return sum(1 for r in msg.ranges if math.isfinite(r) and lo <= r <= hi)


class ScanGate(Node):

    def __init__(self):
        super().__init__('scan_gate')
        self.declare_parameter('scan_in', '/scan_filtered')
        self.declare_parameter('scan_out', '/scan_slam')
        self.declare_parameter('min_beams', 30)
        # Returns past this (m) don't count: single far hits are mostly noise. 0 = range_max.
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('pass_first', 3)
        self.declare_parameter('report_s', 30.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.min_beams = int(g('min_beams'))
        self.max_range = float(g('max_range'))
        self.pass_left = int(g('pass_first'))
        self.pub = self.create_publisher(LaserScan, g('scan_out'), qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('scan_in'), self.on_scan, qos_profile_sensor_data)
        self.passed = self.dropped = 0
        self.gated = False
        self.create_timer(float(g('report_s')), self.report)
        self.get_logger().info(
            'scan_gate: %s -> %s when >= %d returns within %.1f m'
            % (g('scan_in'), g('scan_out'), self.min_beams, self.max_range))

    def on_scan(self, msg):
        n = count_returns(msg, self.max_range)
        if self.pass_left > 0 or n >= self.min_beams:
            self.pass_left = max(0, self.pass_left - 1)
            self.pub.publish(msg)
            self.passed += 1
            if self.gated:
                self.gated = False
                self.get_logger().info('lidar sees enough again (%d returns): SLAM resumes' % n)
            return
        self.dropped += 1
        blank = LaserScan()
        blank.header = msg.header
        blank.angle_min, blank.angle_max = msg.angle_min, msg.angle_max
        blank.angle_increment, blank.time_increment = msg.angle_increment, msg.time_increment
        blank.scan_time, blank.range_min, blank.range_max = (
            msg.scan_time, msg.range_min, msg.range_max)
        blank.ranges = [math.inf] * len(msg.ranges)
        self.pub.publish(blank)
        if not self.gated:
            self.gated = True
            self.get_logger().warn(
                'only %d lidar returns (< %d): holding map -> odom, driving on odometry'
                % (n, self.min_beams))

    def report(self):
        total = self.passed + self.dropped
        if total:
            self.get_logger().info('scans to SLAM: %d passed, %d blanked (%.0f %%)'
                                   % (self.passed, self.dropped, 100.0 * self.dropped / total))
        self.passed = self.dropped = 0


def main():
    rclpy.init()
    node = ScanGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
