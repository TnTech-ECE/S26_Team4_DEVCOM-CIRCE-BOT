#!/usr/bin/env python3
"""Drop lidar returns that are the ground: /scan -> /scan_filtered.

Two cuts, both only ever remove returns:

1. Flat-ground cut (tilt only). The EKF runs two_d_mode, so TF says the robot is level and
   the costmap can't filter ground returns by height. This uses /imu/data attitude to cut
   each beam at the range where it would hit flat ground (height / dz), keeping up-slope
   beams. Off below min_tilt_deg.

2. Terrain cut (any tilt). The lidar's scan plane is only lidar_height above the ground,
   so a ramp, hill or kerb that rises above it is a real lidar return that looks like a
   wall (the indoor ramp's upper end, seen from the floor). terrain_node's /terrain/heights
   says where the depth camera measured drivable ground and how high it is. A return is
   dropped only when the 3x3 cells around its hit point look like one smooth drivable
   surface: at least ground_min_cells measured, none lethal, their heights within
   step_lethal of each other (terrain_node's own step limit), and the hit within
   ground_margin of every one of them; AND that surface continues back toward the robot:
   along the beam, the ground_trace metres before the hit are mostly measured
   (ground_trace_known), none lethal, and no 5 cm step is steeper than slope_lethal.
   The trace is what separates a ramp from a wall: the camera's near-horizon rows sample
   a wall face only around its own height, so in a height-per-cell map the face looks like
   a smooth surface at lidar height -- but an island, with unmeasured floor or a height
   jump in front of it, where a ramp is measured all the way down. Boxes, legs, drop-offs
   and anything unseen keep their returns. With no recent terrain map or odometry this cut
   is skipped, so a dead camera leaves cut 1 only.

Dropped returns become inf in /scan_filtered; the costmaps set inf_is_valid so a no-return
beam still clears. For debugging, the removed returns are also published at their true
range on scan_ground_out (show it in RViz to see exactly what was cut).

Scan bearings are in the lidar's own frame, which is not the body frame: the A1 is
mounted yawed 180 deg (motor to the rear), so bearing 0 points backwards. The mount is
read once from /tf_static (robot_frame <- scan frame), so the URDF stays the only place it
is defined. Until it arrives, scans pass through unfiltered.
"""
import math

import numpy as np
import rclpy
import tf2_ros
from circe_msgs.msg import TerrainMap
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ScanPitchFilter(Node):
    def __init__(self):
        super().__init__('scan_pitch_filter')

        self.declare_parameter('scan_in', '/scan')
        self.declare_parameter('scan_out', '/scan_filtered')
        # The returns this node removed, at their true range (debug view for RViz).
        self.declare_parameter('scan_ground_out', '/scan_ground')
        self.declare_parameter('imu_topic', '/imu/data')
        # Body frame the IMU attitude is in; the scan's mount rotation is looked up against it.
        self.declare_parameter('robot_frame', 'base_link')
        # lidar_mount_z; base_link is at ground level.
        self.declare_parameter('lidar_height', 0.229)
        self.declare_parameter('range_margin', 0.85)
        self.declare_parameter('min_tilt_deg', 3.0)
        # Never cut nearer than this, so close obstacles stay visible.
        self.declare_parameter('min_keep_range', 0.35)
        self.declare_parameter('imu_timeout', 0.5)
        # Terrain cut (see module docstring).
        self.declare_parameter('use_terrain_ground', True)
        self.declare_parameter('terrain_topic', '/terrain/heights')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('ground_margin', 0.06)
        self.declare_parameter('ground_min_cells', 3)
        # terrain_node's step limit (shared key in terrain.yaml): max height spread in the 3x3.
        self.declare_parameter('step_lethal', 0.06)
        self.declare_parameter('slope_lethal', 0.44)
        self.declare_parameter('ground_trace', 0.5)
        self.declare_parameter('ground_trace_known', 0.6)
        self.declare_parameter('terrain_timeout', 1.0)
        self.declare_parameter('odom_timeout', 0.5)
        # terrain_node's lethal value in TerrainMap.cost (shared key in terrain.yaml).
        self.declare_parameter('lethal_cost', 100)

        g = lambda n: self.get_parameter(n).value
        self.scan_out_topic = g('scan_out')
        self.h = float(g('lidar_height'))
        self.margin = float(g('range_margin'))
        self.min_tilt = math.radians(float(g('min_tilt_deg')))
        self.min_keep = float(g('min_keep_range'))
        self.imu_timeout = float(g('imu_timeout'))
        self.robot_frame = g('robot_frame')
        self.use_terrain = bool(g('use_terrain_ground'))
        self.ground_margin = float(g('ground_margin'))
        self.ground_min_cells = int(g('ground_min_cells'))
        self.max_step = float(g('step_lethal'))
        self.max_slope = math.tan(float(g('slope_lethal')))
        self.trace = float(g('ground_trace'))
        self.trace_known = float(g('ground_trace_known'))
        self.terrain_timeout = float(g('terrain_timeout'))
        self.odom_timeout = float(g('odom_timeout'))
        self.lethal = int(g('lethal_cost'))

        self.roll = 0.0
        self.pitch = 0.0
        self.imu_stamp = None
        self._beams = None           # body-frame beam directions; recomputed only if the scan
        self._beams_key = None       # geometry or frame changes
        self._mounts = {}            # scan frame -> (3x3 rotation, translation) in robot_frame
        self._warned_no_imu = False
        self._warned_no_tf = False
        self._warned_terrain = None  # reason the terrain cut was last skipped, logged once
        self._flat_scans = 0
        self._terrain_scans = 0
        self.terrain = None          # (TerrainMap header/geometry, z HxW, cost HxW, received)
        self.odom = None             # (x, y, yaw, frame, received)

        # Only /tf_static: the mount never moves, and parsing every /tf message in Python
        # costs Pi CPU for nothing.
        self.tf_buffer = tf2_ros.Buffer()
        self.create_subscription(
            TFMessage, '/tf_static', self.on_tf_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST))

        self.pub = self.create_publisher(LaserScan, self.scan_out_topic, qos_profile_sensor_data)
        self.ground_pub = self.create_publisher(
            LaserScan, g('scan_ground_out'), qos_profile_sensor_data)
        self.create_subscription(Imu, g('imu_topic'), self.on_imu, qos_profile_sensor_data)
        if self.use_terrain:
            self.create_subscription(TerrainMap, g('terrain_topic'), self.on_terrain, 1)
            self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.create_subscription(LaserScan, g('scan_in'), self.on_scan, qos_profile_sensor_data)

        self.get_logger().info(
            'scan_pitch_filter: %s -> %s | lidar %.3f m, margin %.2f, deadband %.1f deg | '
            'terrain cut %s (ground_margin %.2f m)'
            % (g('scan_in'), self.scan_out_topic, self.h, self.margin, float(g('min_tilt_deg')),
               ('on: ' + g('terrain_topic')) if self.use_terrain else 'off', self.ground_margin))

    # ---- inputs --------------------------------------------------------------------

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf_buffer.set_transform_static(t, 'tf_static')

    def on_imu(self, msg):
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        self.pitch = math.asin(max(-1.0, min(1.0, sinp)))
        self.roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                               1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        self.imu_stamp = self.get_clock().now()

    def on_terrain(self, msg):
        h, w = int(msg.height), int(msg.width)
        if h == 0 or w == 0 or len(msg.ground_z) != h * w or len(msg.cost) != h * w:
            return
        z = np.asarray(msg.ground_z, dtype=np.float32).reshape(h, w)
        c = np.asarray(msg.cost, dtype=np.int8).reshape(h, w)
        self.terrain = (msg, z, c, self.get_clock().now())

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, yaw, msg.header.frame_id, self.get_clock().now())

    def _mount(self, frame):
        """(rotation, translation) of the scan frame in robot_frame, or None until known."""
        m = self._mounts.get(frame)
        if m is None:
            try:
                t = self.tf_buffer.lookup_transform(self.robot_frame, frame, Time())
            except tf2_ros.TransformException:
                return None
            tr = t.transform.translation
            m = (quat_to_matrix(t.transform.rotation), np.array([tr.x, tr.y, tr.z]))
            self._mounts[frame] = m
            self.get_logger().info(
                'lidar mount: %s is yawed %.1f deg, %.3f m up in %s'
                % (frame, math.degrees(math.atan2(m[0][1, 0], m[0][0, 0])), tr.z,
                   self.robot_frame))
        return m

    def _body_beams(self, msg, rot):
        """Unit beam directions in robot_frame, shape (3, n)."""
        key = (msg.header.frame_id, msg.angle_min, msg.angle_increment, len(msg.ranges))
        if key != self._beams_key:
            phi = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
            self._beams = rot @ np.vstack([np.cos(phi), np.sin(phi), np.zeros_like(phi)])
            self._beams_key = key
        return self._beams

    # ---- cuts ----------------------------------------------------------------------

    def _skip_terrain(self, why):
        if self._warned_terrain != why:
            self._warned_terrain = why
            self.get_logger().info('terrain cut skipped: %s' % why)
        return None

    def _terrain_ground(self, ranges, cand, beams, trans, now):
        """Mask of returns that land on camera-measured drivable ground, or None."""
        if self.terrain is None:
            return self._skip_terrain('no %s yet' % self.get_parameter('terrain_topic').value)
        if self.odom is None:
            return self._skip_terrain('no %s yet' % self.get_parameter('odom_topic').value)
        tm, zg, cg, t_rx = self.terrain
        x_r, y_r, yaw, odom_frame, o_rx = self.odom
        if (now - t_rx).nanoseconds > self.terrain_timeout * 1e9:
            return self._skip_terrain('terrain map older than %.1f s' % self.terrain_timeout)
        if (now - o_rx).nanoseconds > self.odom_timeout * 1e9:
            return self._skip_terrain('odometry older than %.1f s' % self.odom_timeout)
        if odom_frame != tm.header.frame_id:
            return self._skip_terrain('odometry in %s, terrain in %s'
                                      % (odom_frame, tm.header.frame_id))
        if self._warned_terrain is not None:
            self._warned_terrain = None
            self.get_logger().info('terrain cut active')

        idx = np.nonzero(cand)[0]
        mask = np.zeros(ranges.shape, dtype=bool)
        if idx.size == 0:
            return mask
        # Same convention as terrain_node: the sensor sits at its level-TF position
        # (base_link at z = 0) and only the beam direction gets the IMU roll/pitch.
        c, s = math.cos(yaw), math.sin(yaw)
        lx = x_r + c * trans[0] - s * trans[1]
        ly = y_r + s * trans[0] + c * trans[1]
        lz = trans[2]
        bx, by, bz = beams[0][idx], beams[1][idx], beams[2][idx]
        sp, cp = math.sin(self.pitch), math.cos(self.pitch)
        sr, cr = math.sin(self.roll), math.cos(self.roll)
        v1y, v1z = cr * by - sr * bz, sr * by + cr * bz          # Rx(roll)
        v2x, v2z = cp * bx + sp * v1z, -sp * bx + cp * v1z       # Ry(pitch)
        r = ranges[idx].astype(np.float64)
        hx = lx + r * (c * v2x - s * v1y)                        # Rz(yaw)
        hy = ly + r * (s * v2x + c * v1y)
        hz = lz + r * v2z

        res, h, w = float(tm.resolution), zg.shape[0], zg.shape[1]
        gx = np.floor((hx - tm.origin_x) / res).astype(np.int64)
        gy = np.floor((hy - tm.origin_y) / res).astype(np.int64)
        n_known = np.zeros(idx.size, dtype=np.int64)
        lethal = np.zeros(idx.size, dtype=bool)
        zmin = np.full(idx.size, np.inf)
        zmax = np.full(idx.size, -np.inf)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                x, y = gx + dx, gy + dy
                inside = (x >= 0) & (x < w) & (y >= 0) & (y < h)
                xc, yc = np.clip(x, 0, w - 1), np.clip(y, 0, h - 1)
                z, cost = zg[yc, xc], cg[yc, xc]
                lethal |= inside & (cost >= self.lethal)
                seen = inside & np.isfinite(z)
                n_known += seen
                zmin = np.where(seen, np.minimum(zmin, z), zmin)
                zmax = np.where(seen, np.maximum(zmax, z), zmax)
        m = self.ground_margin
        ground = ((n_known >= self.ground_min_cells) & ~lethal
                  & (zmax - zmin <= self.max_step)          # one smooth surface, no step
                  & (hz >= zmax - m) & (hz <= zmin + m))    # the hit lies on it
        if ground.any():
            ground[ground] = self._continues_back(
                hx[ground], hy[ground], lx, ly, hz[ground], tm, zg, cg)
        mask[idx[ground]] = True
        return mask

    def _continues_back(self, hx, hy, lx, ly, hz, tm, zg, cg):
        """True where the surface under each hit is measured back toward the lidar."""
        res, h, w = float(tm.resolution), zg.shape[0], zg.shape[1]
        k = max(1, int(round(self.trace / res)))
        dx, dy = lx - hx, ly - hy
        norm = np.maximum(np.hypot(dx, dy), 1e-6)
        steps = res * np.arange(1, k + 1)                       # (k,)
        px = hx[:, None] + (dx / norm)[:, None] * steps[None, :]
        py = hy[:, None] + (dy / norm)[:, None] * steps[None, :]
        gx = np.floor((px - tm.origin_x) / res).astype(np.int64)
        gy = np.floor((py - tm.origin_y) / res).astype(np.int64)
        inside = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        xc, yc = np.clip(gx, 0, w - 1), np.clip(gy, 0, h - 1)
        z = np.where(inside, zg[yc, xc], np.nan)
        lethal = (inside & (cg[yc, xc] >= self.lethal)).any(axis=1)
        known = np.isfinite(z)
        enough = known.mean(axis=1) >= self.trace_known
        # Between consecutive measured samples (starting from the hit itself), the height
        # may change by the slope limit over their distance plus half ground_margin of
        # sensor noise. A wall face's 0.2 m jump to the floor in front is far over that.
        noise = 0.5 * self.ground_margin
        prev_z = hz.astype(np.float64).copy()
        prev_d = np.zeros(hz.shape)
        worst = np.full(hz.shape, -np.inf)
        for j in range(k):
            ok = known[:, j]
            excess = np.abs(z[:, j] - prev_z) - self.max_slope * (steps[j] - prev_d)
            worst = np.where(ok, np.maximum(worst, excess), worst)
            prev_z = np.where(ok, z[:, j], prev_z)
            prev_d = np.where(ok, steps[j], prev_d)
        return enough & ~lethal & (worst <= noise)

    def on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.intensities = msg.intensities

        # No recent IMU: fail open and pass the scan through.
        now = self.get_clock().now()
        stale = (self.imu_stamp is None or
                 (now - self.imu_stamp).nanoseconds > self.imu_timeout * 1e9)
        if stale:
            if not self._warned_no_imu:
                self._warned_no_imu = True
                self.get_logger().warn(
                    'no recent %s; passing /scan through unfiltered. Ground returns on '
                    'inclines will reach the costmap.' % self.get_parameter('imu_topic').value)
            out.ranges = msg.ranges
            self.pub.publish(out)
            return
        self._warned_no_imu = False

        # No mount yet: bearings can't be put in the body frame. Fail open.
        mount = self._mount(msg.header.frame_id)
        if mount is None:
            if not self._warned_no_tf:
                self._warned_no_tf = True
                self.get_logger().warn(
                    'no /tf_static %s -> %s yet; passing /scan through unfiltered.'
                    % (self.robot_frame, msg.header.frame_id))
            out.ranges = msg.ranges
            self.pub.publish(out)
            return
        rot, trans = mount

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        # Only real returns beyond the safety floor: scan_sector_filter's masked beams are
        # range_max + 1 (already "no return"), and close obstacles always stay.
        real = (np.isfinite(ranges) & (ranges <= msg.range_max) & (ranges >= msg.range_min)
                & (ranges >= self.min_keep))
        beams = self._body_beams(msg, rot)

        # 1) Flat-ground cut, only when tilted.
        tilt = math.hypot(self.pitch, self.roll)
        flat = np.zeros(ranges.shape, dtype=bool)
        cut = None
        if tilt >= self.min_tilt:
            bx, by, bz = beams
            # Downward component of each beam under the body's attitude (R = Ry(p) Rx(r)).
            sp, cp = math.sin(self.pitch), math.cos(self.pitch)
            sr, cr = math.sin(self.roll), math.cos(self.roll)
            dz = sp * bx - cp * sr * by - cp * cr * bz
            cut = np.full(dz.shape, np.inf)
            down = dz > 1e-6                       # beams angled below horizontal
            cut[down] = self.h / dz[down] * self.margin
            flat = real & (ranges >= cut)

        # 2) Terrain cut, any tilt.
        ground = None
        if self.use_terrain:
            ground = self._terrain_ground(ranges, real & ~flat, beams, trans, now)

        killed = flat if ground is None else (flat | ground)
        out.ranges = np.where(killed, np.inf, ranges).tolist()
        self.pub.publish(out)
        # Debug copy: removed returns at their range, everything else no-return.
        cl = LaserScan()
        cl.header, cl.angle_min, cl.angle_max = out.header, out.angle_min, out.angle_max
        cl.angle_increment, cl.time_increment = out.angle_increment, out.time_increment
        cl.scan_time, cl.range_min, cl.range_max = out.scan_time, out.range_min, out.range_max
        cl.ranges = np.where(killed, ranges, np.inf).tolist()
        self.ground_pub.publish(cl)

        n_flat = int(flat.sum())
        if n_flat:
            self._flat_scans += 1
            if self._flat_scans % 25 == 1:
                down_cut = cut[np.isfinite(cut)] if cut is not None else np.array([])
                self.get_logger().info(
                    'tilt %.1f deg: dropped %d flat-ground returns (nearest cut %.2f m)'
                    % (math.degrees(tilt), n_flat,
                       float(down_cut.min()) if down_cut.size else float('nan')))
        n_ground = int(ground.sum()) if ground is not None else 0
        if n_ground:
            self._terrain_scans += 1
            if self._terrain_scans % 25 == 1:
                self.get_logger().info(
                    'terrain: dropped %d returns on camera-measured drivable ground '
                    '(tilt %.1f deg)' % (n_ground, math.degrees(tilt)))


def main():
    rclpy.init()
    node = ScanPitchFilter()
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
