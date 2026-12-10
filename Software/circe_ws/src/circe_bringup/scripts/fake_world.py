#!/usr/bin/env python3
"""Stand-in for the lidar, terrain_node and slam_toolbox, from a synthetic 2D world.

    ros2 launch circe_bringup nav2_bench.launch.py

Nav2 load testing only. A seeded field of box obstacles (same world every run) is
raytraced from the fake_base pose, so obstacles stay put as the robot drives and the
costmaps do real marking/clearing work. Publishes what Nav2 subscribes to:

    /scan, /scan_filtered   LaserScan in lidar_link, A1-like (720 beams, 5.5 Hz)
    /terrain/grid           12 m OccupancyGrid in odom, 5 Hz, filled only in the
                            camera's forward ROI (like terrain_node)
    /map                    revealed within lidar range of where the robot has been,
                            unknown elsewhere, every 5 s (like slam_toolbox)
    map -> odom             identity, 50 Hz (slam_toolbox transform_publish_period)

world_map swaps the random field for a map_server-style YAML + PGM (a name in
circe_bringup/maps, or a path), e.g. world_map:=ring_10m. The map's origin and size
replace world_min_*/world_size_*; outside it counts as free space.
"""

import array
import math
import os

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


class FakeWorld(Node):

    def __init__(self):
        super().__init__('fake_world')
        p = self.declare_parameters('', [
            ('seed', 7),
            # '' = seeded random field; else a map YAML (name in circe_bringup/maps or path).
            ('world_map', ''),
            ('resolution', 0.05),
            ('world_min_x', -10.0),
            ('world_min_y', -15.0),
            ('world_size_x', 70.0),
            ('world_size_y', 30.0),
            ('obstacles_per_m2', 0.02),
            ('obstacle_min', 0.3),
            ('obstacle_max', 1.5),
            # Kept obstacle-free: the start and the mission target.
            ('clear_x', 40.0),
            ('clear_y', 0.0),
            ('clear_radius', 3.0),
            # lidar_a1.yaml / health_monitor.yaml: Standard mode, ~5.5 Hz.
            ('scan_rate', 5.5),
            ('scan_beams', 720),
            ('range_min', 0.15),
            ('range_max', 12.0),
            ('lidar_frame', 'lidar_link'),
            # terrain.yaml
            ('terrain_rate', 5.0),
            ('terrain_size', 12.0),
            ('roi_min_range', 0.6),
            ('roi_max_range', 4.0),
            ('roi_half_width', 2.0),
            # mapper_params_circe.yaml
            ('map_period', 5.0),
            ('tf_rate', 50.0),
        ])
        self.cfg = {d.name: d.value for d in p}
        c = self.cfg

        if c['world_map']:
            self.occ = self._load_world(c['world_map'])
        else:
            self.res = float(c['resolution'])
            self.x0, self.y0 = float(c['world_min_x']), float(c['world_min_y'])
            self.nx = int(round(c['world_size_x'] / self.res))
            self.ny = int(round(c['world_size_y'] / self.res))
            self.occ = self._make_world()
        self.cost = np.where(self.occ, 100, 0).astype(np.int8)
        self.seen = np.zeros_like(self.occ)

        self.pose = None            # (x, y, yaw, stamp) from /odometry/filtered
        self.lidar = None           # (x, y, yaw) of lidar_link in base_link

        n = int(c['scan_beams'])
        self.angles = -math.pi + np.arange(n) * (2.0 * math.pi / n)
        self.steps = np.arange(float(c['range_min']), float(c['range_max']), self.res)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf = TransformBroadcaster(self)

        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)
        self.scan_pubs = [
            self.create_publisher(LaserScan, t, qos_profile_sensor_data)
            for t in ('/scan', '/scan_filtered')]
        self.terrain_pub = self.create_publisher(OccupancyGrid, '/terrain/grid', 1)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)

        self.create_timer(1.0 / float(c['scan_rate']), self._publish_scan)
        self.create_timer(1.0 / float(c['terrain_rate']), self._publish_terrain)
        self.create_timer(1.0, self._reveal)
        self.create_timer(float(c['map_period']), self._publish_map)
        self.create_timer(1.0 / float(c['tf_rate']), self._publish_map_to_odom)

        if c['world_map']:
            self.get_logger().info(
                'fake_world: map %s, %.1f x %.1f m from (%.1f, %.1f)'
                % (self.map_path, self.nx * self.res, self.ny * self.res, self.x0, self.y0))
        else:
            self.get_logger().info(
                'fake_world: %d obstacles in %.0f x %.0f m (seed %d)'
                % (self.n_obstacles, c['world_size_x'], c['world_size_y'], c['seed']))

    # -- world ------------------------------------------------------------------------

    def _make_world(self):
        c = self.cfg
        rng = np.random.default_rng(int(c['seed']))
        occ = np.zeros((self.ny, self.nx), dtype=bool)
        occ[:2, :] = occ[-2:, :] = occ[:, :2] = occ[:, -2:] = True     # boundary walls

        clear = [(0.0, 0.0), (float(c['clear_x']), float(c['clear_y']))]
        r_clear = float(c['clear_radius'])
        area = c['world_size_x'] * c['world_size_y']
        self.n_obstacles = 0
        for _ in range(int(area * float(c['obstacles_per_m2']))):
            w, h = rng.uniform(c['obstacle_min'], c['obstacle_max'], size=2)
            x = rng.uniform(self.x0, self.x0 + c['world_size_x'])
            y = rng.uniform(self.y0, self.y0 + c['world_size_y'])
            if any(math.hypot(x - cx, y - cy) < r_clear + max(w, h) for cx, cy in clear):
                continue
            i0, i1 = self._ix(x - w / 2), self._ix(x + w / 2) + 1
            j0, j1 = self._iy(y - h / 2), self._iy(y + h / 2) + 1
            occ[max(j0, 0):max(j1, 0), max(i0, 0):max(i1, 0)] = True
            self.n_obstacles += 1
        return occ

    def _load_world(self, name):
        """Occupancy from a map_server YAML + binary PGM (P5). Sets res, origin, size."""
        path = name
        if os.sep not in name:
            path = os.path.join(get_package_share_directory('circe_bringup'), 'maps',
                                name if name.endswith('.yaml') else name + '.yaml')
        self.map_path = path
        with open(path) as f:
            meta = yaml.safe_load(f)
        image = os.path.join(os.path.dirname(path), meta['image'])
        with open(image, 'rb') as f:
            data = f.read()
        # PGM header: magic, width, height, maxval, with '#' comments allowed between.
        fields, pos = [], 0
        while len(fields) < 4:
            while data[pos:pos + 1].isspace():
                pos += 1
            if data[pos:pos + 1] == b'#':
                pos = data.index(b'\n', pos) + 1
                continue
            end = pos
            while not data[end:end + 1].isspace():
                end += 1
            fields.append(data[pos:end])
            pos = end
        if fields[0] != b'P5' or int(fields[3]) > 255:
            raise RuntimeError('%s: only 8-bit binary PGM (P5) is supported' % image)
        w, h = int(fields[1]), int(fields[2])
        pix = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos + 1).reshape(h, w)
        p = pix / 255.0 if meta.get('negate', 0) else (255 - pix) / 255.0
        self.res = float(meta['resolution'])
        self.x0, self.y0 = float(meta['origin'][0]), float(meta['origin'][1])
        self.nx, self.ny = w, h
        self.n_obstacles = 0
        return (p > float(meta.get('occupied_thresh', 0.65)))[::-1].copy()   # row 0 = y min

    def _ix(self, x):
        return int((x - self.x0) / self.res)

    def _iy(self, y):
        return int((y - self.y0) / self.res)

    def _lookup(self, xs, ys):
        """Occupancy at world points; outside the world counts as free."""
        ix = ((xs - self.x0) / self.res).astype(np.int32)
        iy = ((ys - self.y0) / self.res).astype(np.int32)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.zeros(xs.shape, dtype=bool)
        out[inside] = self.occ[iy[inside], ix[inside]]
        return out, ix, iy, inside

    # -- inputs -----------------------------------------------------------------------

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                     msg.header.stamp)

    def _lidar_mount(self):
        if self.lidar is None:
            try:
                t = self.tf_buffer.lookup_transform(
                    'base_link', self.cfg['lidar_frame'], rclpy.time.Time()).transform
            except Exception:
                return None
            q = t.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.lidar = (t.translation.x, t.translation.y, yaw)
        return self.lidar

    # -- outputs ----------------------------------------------------------------------

    def _publish_scan(self):
        mount = self._lidar_mount()
        if self.pose is None or mount is None:
            return
        rx, ry, ryaw, stamp = self.pose
        lx, ly, lyaw = mount
        ox = rx + lx * math.cos(ryaw) - ly * math.sin(ryaw)
        oy = ry + lx * math.sin(ryaw) + ly * math.cos(ryaw)

        ang = ryaw + lyaw + self.angles
        xs = ox + np.cos(ang)[:, None] * self.steps[None, :]
        ys = oy + np.sin(ang)[:, None] * self.steps[None, :]
        hit, _, _, _ = self._lookup(xs, ys)
        first = hit.argmax(axis=1)
        ranges = np.where(hit.any(axis=1), self.steps[first], np.inf).astype(np.float32)

        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = self.cfg['lidar_frame']
        msg.angle_min = float(self.angles[0])
        msg.angle_max = float(self.angles[-1])
        msg.angle_increment = float(self.angles[1] - self.angles[0])
        msg.scan_time = 1.0 / float(self.cfg['scan_rate'])
        msg.time_increment = msg.scan_time / len(self.angles)
        msg.range_min = float(self.cfg['range_min'])
        msg.range_max = float(self.cfg['range_max'])
        msg.ranges = array.array('f', ranges.tobytes())
        for pub in self.scan_pubs:
            pub.publish(msg)

    def _publish_terrain(self):
        if self.pose is None:
            return
        c = self.cfg
        rx, ry, ryaw, stamp = self.pose
        n = int(round(c['terrain_size'] / self.res))
        half = n * self.res * 0.5
        ox = math.floor((rx - half) / self.res) * self.res
        oy = math.floor((ry - half) / self.res) * self.res

        centres = (np.arange(n) + 0.5) * self.res
        gx, gy = np.meshgrid(ox + centres, oy + centres)
        dx, dy = gx - rx, gy - ry
        fwd = dx * math.cos(ryaw) + dy * math.sin(ryaw)
        lat = -dx * math.sin(ryaw) + dy * math.cos(ryaw)
        roi = ((fwd >= c['roi_min_range']) & (fwd <= c['roi_max_range'])
               & (np.abs(lat) <= c['roi_half_width']))

        out = np.full((n, n), -1, dtype=np.int8)
        hit, _, _, _ = self._lookup(gx[roi], gy[roi])
        out[roi] = np.where(hit, 100, 0)

        msg = OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.info.resolution = self.res
        msg.info.width = msg.info.height = n
        msg.info.origin.position.x = ox
        msg.info.origin.position.y = oy
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', out.tobytes())
        self.terrain_pub.publish(msg)

    def _reveal(self):
        """Mark the world as seen within lidar range of the robot (ignores occlusion)."""
        if self.pose is None:
            return
        rx, ry = self.pose[0], self.pose[1]
        r = int(self.cfg['range_max'] / self.res)
        cx, cy = self._ix(rx), self._iy(ry)
        x0, x1 = max(cx - r, 0), min(cx + r + 1, self.nx)
        y0, y1 = max(cy - r, 0), min(cy + r + 1, self.ny)
        if x0 >= x1 or y0 >= y1:
            return
        yy, xx = np.ogrid[y0:y1, x0:x1]
        self.seen[y0:y1, x0:x1] |= (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r

    def _publish_map(self):
        if not self.seen.any():
            return
        out = np.full(self.occ.shape, -1, dtype=np.int8)
        out[self.seen] = self.cost[self.seen]

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = self.res
        msg.info.width, msg.info.height = self.nx, self.ny
        msg.info.origin.position.x = self.x0
        msg.info.origin.position.y = self.y0
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', out.tobytes())
        self.map_pub.publish(msg)

    def _publish_map_to_odom(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = FakeWorld()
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
