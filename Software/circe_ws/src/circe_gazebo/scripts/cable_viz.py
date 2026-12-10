#!/usr/bin/env python3
"""Draw the tether in RViz from /spool/status: what is on the ground and how taut it is.

    /spool/status, /odometry/filtered  ->  cable_viz  ->  /spool/markers (MarkerArray)

Works the same against spool_sim and, once teensy_bridge.py publishes /spool/status,
the real spool. When the spool is armed, the spot under it becomes the anchor. From
then on the path the spool travels is the route the cable lies along, and the cable
paid out is (cable on the drum at the anchor) - (cable on the drum now).

    green   paid out matches the path driven
    yellow  slack: more paid out than driven (the 3% overspeed shows up here slowly)
    red     taut: driven further than paid out, i.e. the rover is pulling the cable

Winding in shortens the line on the ground. A visual check, not cable physics.
Rover pose comes from odometry rather than /tf, which costs a lot in rclpy on the Pi;
the spool's offset on the rover is read once from /tf_static.
"""

import math

from builtin_interfaces.msg import Duration
from circe_msgs.msg import SpoolStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration as RclDuration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from visualization_msgs.msg import Marker, MarkerArray

GREEN = ColorRGBA(r=0.1, g=0.85, b=0.2, a=1.0)
YELLOW = ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0)
RED = ColorRGBA(r=1.0, g=0.15, b=0.1, a=1.0)
ORANGE = ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0)
WHITE = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(pts):
    return sum(dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def cut(pts, length):
    """The first `length` metres of the polyline `pts`."""
    out = [pts[0]]
    left = length
    for a, b in zip(pts, pts[1:]):
        d = dist(a, b)
        if d >= left:
            f = left / d if d > 0 else 0.0
            out.append(tuple(a[k] + (b[k] - a[k]) * f for k in range(3)))
            return out
        out.append(b)
        left -= d
    return out


class CableViz(Node):

    def __init__(self):
        super().__init__('cable_viz')
        g = lambda n, v: self.declare_parameter(n, v).value     # noqa: E731
        odom_topic = g('odom_topic', '/odometry/filtered')
        self.base_frame = g('base_frame', 'base_link')
        # Static frame on the spool; the cable leaves exit_height above it (drum axis).
        self.exit_frame = g('exit_frame', 'spool_mount_link')
        self.exit_height = float(g('exit_height', 0.14))
        self.spacing = float(g('point_spacing', 0.25))
        self.taut_tol = float(g('taut_tolerance_m', 0.3))
        self.slack_tol = float(g('slack_tolerance_m', 1.0))
        self.slack_frac = float(g('slack_tolerance_frac', 0.05))
        rate = float(g('rate', 5.0))

        self.offset = None          # exit_frame origin in base_frame (x, y, z)
        self.pose = None            # (frame, x, y, z, yaw) from odometry
        self.status = None
        self.status_time = None
        self.anchor_cable = None    # cable_on_m when armed; None = no cable laid
        self.trail = []             # ground points from the anchor, (x, y, z)

        self.pub = self.create_publisher(MarkerArray, '/spool/markers', 10)
        self.create_subscription(SpoolStatus, '/spool/status', self._on_status, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.tf = Buffer()
        self.create_subscription(
            TFMessage, '/tf_static', self._on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / rate, self._draw)

    def _on_tf_static(self, msg):
        if self.offset is not None:
            return
        for t in msg.transforms:
            self.tf.set_transform_static(t, 'tf_static')
        try:
            t = self.tf.lookup_transform(self.base_frame, self.exit_frame, Time())
        except Exception:                                       # noqa: BLE001
            return
        v = t.transform.translation
        self.offset = (v.x, v.y, v.z)
        self.get_logger().info(
            '%s is at (%.3f, %.3f, %.3f) in %s'
            % (self.exit_frame, v.x, v.y, v.z, self.base_frame))

    def _on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.header.frame_id, p.x, p.y, p.z, yaw)

    def _on_status(self, msg):
        self.status = msg
        self.status_time = self.get_clock().now()

    def _spool_point(self):
        """Ground point under the cable exit, and the exit itself, in the odom frame."""
        _, x, y, z, yaw = self.pose
        ox, oy, oz = self.offset
        gx = x + ox * math.cos(yaw) - oy * math.sin(yaw)
        gy = y + ox * math.sin(yaw) + oy * math.cos(yaw)
        return (gx, gy, z), (gx, gy, z + oz + self.exit_height)

    def _update_trail(self, ground, s):
        if self.anchor_cable is None:
            if s.run:
                self.anchor_cable = s.cable_on_m
                self.trail = [ground]
                self.get_logger().info('spool armed: cable anchored at (%.2f, %.2f)'
                                       % ground[:2])
            return
        paid = max(0.0, self.anchor_cable - s.cable_on_m)
        if not s.run and paid < 0.05:
            self.anchor_cable = None
            self.trail = []
            self.get_logger().info('cable wound back in; anchor cleared')
            return
        if dist(ground, self.trail[-1]) >= self.spacing:
            self.trail.append(ground)
        # Winding in picks the cable back up, so the route behind it is gone.
        if s.target_rad_s < 0.0 and paid < path_length(self.trail):
            self.trail = cut(self.trail, paid)

    def _draw(self):
        if self.pose is None or self.offset is None:
            return
        frame = self.pose[0]
        ground, exit_pt = self._spool_point()
        markers = MarkerArray()
        stale = (self.status_time is None or self.get_clock().now() - self.status_time
                 > RclDuration(seconds=2.0))
        if stale:
            markers.markers.append(self._label(frame, exit_pt, 'no /spool/status', RED))
            self.pub.publish(markers)
            return

        s = self.status
        self._update_trail(ground, s)
        if self.anchor_cable is None:
            markers.markers += [self._delete(frame, 'cable'), self._delete(frame, 'anchor')]
            markers.markers.append(self._label(
                frame, exit_pt, self._text(s, None, None), WHITE))
            self.pub.publish(markers)
            return

        paid = max(0.0, self.anchor_cable - s.cable_on_m)
        driven = path_length(self.trail) + dist(self.trail[-1], ground)
        error = paid - driven
        if error < -self.taut_tol:
            color = RED
        elif error > max(self.slack_tol, self.slack_frac * driven):
            color = YELLOW
        else:
            color = GREEN

        # On the ground up to the cable paid out (all of it when slack), then up to the
        # drum. When taut, the last stretch cuts the corner, as a pulled cable would.
        laid = cut(self.trail + [ground], min(paid, driven))
        line = self._marker(frame, 'cable', Marker.LINE_STRIP, color)
        line.scale.x = 0.03
        line.points = [Point(x=p[0], y=p[1], z=p[2] + 0.01) for p in laid + [exit_pt]]

        anchor = self._marker(frame, 'anchor', Marker.CYLINDER, ORANGE)
        ax, ay, az = self.trail[0]
        anchor.pose.position = Point(x=ax, y=ay, z=az + 0.15)
        anchor.scale.x = anchor.scale.y = 0.15
        anchor.scale.z = 0.3

        markers.markers += [line, anchor, self._label(
            frame, exit_pt, self._text(s, paid, (driven, error)), color)]
        self.pub.publish(markers)

    @staticmethod
    def _text(s, paid, driven_error):
        lines = ['spool %s   %.1f m on drum' % ('RUN' if s.run else 'off', s.cable_on_m)]
        if paid is not None:
            driven, error = driven_error
            kind = 'slack' if error >= 0 else 'TAUT'
            lines.append('out %.1f m / driven %.1f m  (%s %.2f m)'
                         % (paid, driven, kind, abs(error)))
        lines.append('drum %.2f rad/s  (target %.2f)' % (s.measured_rad_s, s.target_rad_s))
        flags = [n for n, on in (('STALL', s.stall), ('RESERVE', s.at_reserve),
                                 ('SATURATED', s.saturated), ('FULL', s.full)) if on]
        if flags:
            lines.append(' '.join(flags))
        return '\n'.join(lines)

    def _marker(self, frame, ns, kind, color):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.type = kind
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color = color
        m.lifetime = Duration(sec=0)
        return m

    def _label(self, frame, exit_pt, text, color):
        m = self._marker(frame, 'label', Marker.TEXT_VIEW_FACING, color)
        m.pose.position = Point(x=exit_pt[0], y=exit_pt[1], z=exit_pt[2] + 0.45)
        m.scale.z = 0.12
        m.text = text
        return m

    def _delete(self, frame, ns):
        m = Marker()
        m.header.frame_id = frame
        m.ns = ns
        m.action = Marker.DELETE
        return m


def main():
    rclpy.init()
    node = CableViz()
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
