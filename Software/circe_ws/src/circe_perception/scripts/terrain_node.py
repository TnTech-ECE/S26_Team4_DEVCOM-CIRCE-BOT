#!/usr/bin/env python3
"""Terrain traversability for CIRCE, from the D456 depth image.

Reads the depth image, judges each 5 cm patch of ground as drivable or not, and publishes
a graded nav_msgs/OccupancyGrid that Nav2 consumes as a StaticLayer in both costmaps.

    ros2 launch circe_perception terrain.launch.py
    ros2 launch circe_perception terrain.launch.py use_sim_time:=true

Consumes:  /camera/camera/depth/image_rect_raw   16UC1 (hardware, mm) or 32FC1 (gz, m)
           /camera/camera/depth/camera_info      intrinsics
           TF camera_depth_optical_frame -> base_link (static) and -> odom (per frame)
Publishes: /terrain/grid                          OccupancyGrid, 0-100, -1 unknown, in odom
Serves:    ~/clear                                std_srvs/Empty: forget everything outside
                                                  the keep zone (see _forget_unseen)

The grid is persistent in odom (ground closer than ~0.62 m is out of view), and
base_link sits at ground level, so cell z is height above ground.
"""

import array
import math

import numpy as np
import rclpy
from circe_msgs.msg import TerrainMap
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from scipy import ndimage
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


def _quat_to_rot(x, y, z, w):
    """Rotation matrix from a quaternion. Avoids a tf_transformations dependency."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _tf_to_rt(tf):
    t = tf.transform.translation
    q = tf.transform.rotation
    return _quat_to_rot(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


def _matmul(a, b):
    """a @ b as plain left-to-right sums (b is 3x3 or 3xN).

    NumPy's @ goes through BLAS, whose fused multiply-adds round the last bit differently
    from src/terrain_node.cpp. Free-space rays turn that into different cells, so both
    builds use the same arithmetic.
    """
    b = np.asarray(b, dtype=np.float64)
    return np.stack([a[i, 0] * b[0] + a[i, 1] * b[1] + a[i, 2] * b[2] for i in range(3)])


def _grade(value, warn, lethal):
    """Linear ramp from 0 at `warn` to 1 at `lethal`, clamped. Vectorised."""
    if lethal <= warn:
        return (value >= lethal).astype(np.float32)
    return np.clip((value - warn) / (lethal - warn), 0.0, 1.0).astype(np.float32)


class TerrainNode(Node):

    def __init__(self):
        super().__init__('terrain_node')

        p = self.declare_parameters('', [
            ('global_frame', 'odom'),
            ('robot_frame', 'base_link'),
            ('roi_min_range', 0.6),
            ('roi_max_range', 4.0),
            ('roi_max_height', 0.25),
            ('roi_half_width', 2.0),
            ('depth_min', 0.4),
            ('depth_max', 4.5),
            ('pixel_stride', 4),
            ('raised_row_stride', 1),
            ('resolution', 0.05),
            ('grid_size_m', 12.0),
            ('decay', 0.98),
            ('change_threshold', 0.05),
            ('change_frames', 2),
            ('clear_margin', 0.04),
            ('clear_stop_distance', 0.15),
            ('min_points_per_cell', 3.0),
            ('full_confidence_points', 12.0),
            ('min_points_for_lethal', 6.0),
            ('step_warn', 0.03),
            ('step_lethal', 0.06),
            ('slope_warn', 0.17),
            ('slope_lethal', 0.44),
            ('rough_warn', 0.010),
            ('rough_max', 0.040),
            ('rough_max_cost', 60),
            ('drop_warn', 0.04),
            ('drop_lethal', 0.08),
            ('step_window', 3),
            ('slope_window', 9),
            ('min_slope_support', 0.25),
            ('publish_rate', 5.0),
            ('lethal_cost', 100),
            ('publish_debug_cloud', False),
            ('use_imu_attitude', True),
            ('imu_topic', '/imu/data'),
            ('clear_driven', True),
            ('driven_half_length', 0.29),
            ('driven_half_width', 0.20),
            ('shadow_drop', True),
            ('shadow_max_range', 1.5),
            ('shadow_lookback', 2),
            ('shadow_hold', 3.0),
            ('shadow_hold_radius', 1.0),
            ('shadow_clear_gap', 0.3),
            ('shadow_hold_max', 10.0),
            ('shadow_lip_max_z', 0.06),
            ('shadow_gap_tol', 0.3),
            ('shadow_gap_slack', 0.15),
            ('shadow_paint_max', 1.0),
            ('view_depth_window', 2),
            ('forget_unseen', True),
            ('forget_after', 0.0),
            ('keep_ahead', 0.9),
            ('keep_half_width', 0.35),
            ('keep_radius', 0.45),
            ('keep_hold', 5.0),
        ])
        self.cfg = {d.name: d.value for d in p}

        self.res = float(self.cfg['resolution'])
        self.n_cells = int(round(float(self.cfg['grid_size_m']) / self.res))

        # Running per-cell sums, decayed each frame.
        shape = (self.n_cells, self.n_cells)
        self.acc_n = np.zeros(shape, dtype=np.float32)
        self.acc_z = np.zeros(shape, dtype=np.float32)
        self.acc_z2 = np.zeros(shape, dtype=np.float32)
        # Cells the robot's footprint has occupied (always drivable).
        self.driven = np.zeros(shape, dtype=bool)
        # Consecutive frames whose points disagreed with the cell's history.
        self.disagree = np.zeros(shape, dtype=np.uint8)
        # Hidden drop-off: lethal until this time (s); see _detect_shadow_drops.
        self.drop_until = np.zeros(shape, dtype=np.float64)
        # When the drop scan last detected each mark (s); caps the near-robot hold.
        self.drop_seen = np.zeros(shape, dtype=np.float64)
        # This frame's drop-scan paints (1 continuous, 2 drop); see _detect_shadow_drops.
        self.drop_frame = np.zeros(shape, dtype=np.uint8)
        # When the camera last saw each cell (s); see _forget_unseen.
        self.last_view = np.zeros(shape, dtype=np.float64)
        self.publish_time = 0.0
        # World coords (in global_frame) of cell [0, 0]. None until the first robot pose.
        self.origin = None
        self.imu_rpy = None      # (roll, pitch) from the IMU; None until the first message

        self.k = None            # (fx, fy, cx, cy)
        self.row_band = None     # (v_lo, v_hi, first flat-ground row) from camera_info + TF
        self.sample_rows = None  # image rows read each frame (see _on_depth)

        # Own node + thread for the listener so TF keeps arriving while the depth
        # callback waits on it (otherwise every frame was dropped).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        self._unknown = None     # cached all-unknown grid data; see _publish_unknown

        # Depth is best-effort from both the driver and the gz bridge.
        sensor_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )

        self._info_sub = self.create_subscription(
            CameraInfo, 'depth/camera_info', self._on_camera_info, 10)
        self.create_subscription(
            Image, 'depth/image_rect_raw', self._on_depth, sensor_qos)

        if self.cfg['use_imu_attitude']:
            self.create_subscription(
                Imu, self.cfg['imu_topic'], self._on_imu, sensor_qos)

        self.create_service(Empty, '~/clear', self._on_clear)

        self.grid_pub = self.create_publisher(OccupancyGrid, 'grid', 1)
        # Same grid plus per-cell ground height, for scan_pitch_filter's terrain-aware cut.
        self.heights_pub = self.create_publisher(TerrainMap, 'heights', 1)
        self.heights = None   # _classify(): mean ground height per cell, NaN = unobserved
        self.create_timer(1.0 / float(self.cfg['publish_rate']), self._publish)

        self._warned = set()
        self.get_logger().info(
            f'terrain_node up: {self.n_cells}x{self.n_cells} cells @ {self.res} m, '
            f'ROI {self.cfg["roi_min_range"]}-{self.cfg["roi_max_range"]} m')
        if self.cfg['forget_unseen']:
            c = self.cfg
            self.get_logger().info(
                f'forget_unseen: out of view -> forgotten after {c["forget_after"]} s; keep '
                f'zone ({c["keep_ahead"]} m ahead x {c["keep_half_width"]} m half-width, '
                f'{c["keep_radius"]} m radius) after {c["keep_hold"]} s')

    # -- helpers ---------------------------------------------------------------------

    def _warn_once(self, key, msg):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warning(msg)

    def _on_camera_info(self, msg):
        self.k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])
        # Intrinsics are fixed; stop paying for a camera_info callback every frame.
        self.destroy_subscription(self._info_sub)

    def _compute_row_band(self, height):
        """Image rows that can contain ground in the ROI (from intrinsics and TF): rows whose
        centre ray meets the ground, or a surface roi_max_height up (a ramp at lidar height,
        nearly level with the camera), within roi_min_range..roi_max_range."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.cfg['robot_frame'], self.camera_frame, rclpy.time.Time())
        except Exception:
            return None

        rot, trans = _tf_to_rt(tf)
        _, fy, _, cy = self.k
        rmin, rmax = self.cfg['roi_min_range'], self.cfg['roi_max_range']

        rows = []
        ground_first = None
        for v in range(height):
            # Ray through the centre column of row v, in the optical frame (z forward).
            d = _matmul(rot, np.array([0.0, (v - cy) / fy, 1.0]))
            if d[2] >= -1e-6:          # not pointing down; never meets the ground
                continue
            in_roi = False
            for plane_z in (0.0, float(self.cfg['roi_max_height'])):
                if plane_z < 0.0 or plane_z >= trans[2]:
                    continue                # the camera must look down onto the plane
                s = (plane_z - trans[2]) / d[2]
                if s <= 0:
                    continue
                hit = trans + s * d
                ok = rmin <= math.hypot(hit[0], hit[1]) <= rmax
                in_roi = in_roi or ok
                if ok and plane_z == 0.0 and ground_first is None:
                    ground_first = v
            if in_roi:
                rows.append(v)

        if not rows:
            return None
        lo, hi = min(rows), max(rows)
        # (first, last, first flat-ground row); rows before it only see raised surfaces.
        return lo, hi, (lo if ground_first is None else ground_first)

    def _decode(self, msg):
        """Depth image to metres: 16UC1 mm (hardware) or 32FC1 m (Gazebo)."""
        if msg.encoding == '16UC1':
            buf = np.frombuffer(msg.data, dtype=np.uint16)
            img = buf.reshape(msg.height, msg.step // 2)[:, :msg.width]
            return img.astype(np.float32) * 0.001
        if msg.encoding in ('32FC1', '32FC1;'):
            buf = np.frombuffer(msg.data, dtype=np.float32)
            return buf.reshape(msg.height, msg.step // 4)[:, :msg.width]
        self._warn_once('enc', f'unsupported depth encoding {msg.encoding!r}')
        return None

    def _on_imu(self, msg):
        q = msg.orientation
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y))
        self.imu_rpy = (roll, pitch)

    def _attitude_correct(self, rot_odom_cam, stamp):
        """Put the body's real roll/pitch (IMU) back into the camera rotation.

        TF is level (EKF two_d_mode), which made ramps read as walls. Yaw stays from TF.
        """
        if self.imu_rpy is None:
            return rot_odom_cam
        try:
            tfb = self.tf_buffer.lookup_transform(
                self.cfg['global_frame'], self.cfg['robot_frame'],
                stamp, rclpy.duration.Duration(seconds=0.05))
        except Exception:
            return rot_odom_cam

        r_ob, _ = _tf_to_rt(tfb)              # odom <- base_link, yaw only
        r_bc = _matmul(r_ob.T, rot_odom_cam)  # base_link <- camera, the static mount
        yaw = math.atan2(r_ob[1, 0], r_ob[0, 0])
        roll, pitch = self.imu_rpy

        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
        return _matmul(_matmul(_matmul(rz, ry), rx), r_bc)

    def _mark_driven(self, rx, ry, yaw):
        """Mark cells under the footprint as drivable, so the robot can't be trapped by a
        misclassification under its own wheels. Discarded with the grid on recenter.
        The footprint rectangle, not a circle: a circle of the circumscribed radius reached
        ~0.13 m past the front bumper and cleared drop-off edges before the wheels got there.
        """
        if self.origin is None:
            return
        hl = float(self.cfg['driven_half_length'])
        hw = float(self.cfg['driven_half_width'])
        c, s = math.cos(yaw), math.sin(yaw)
        rad = int(math.ceil(math.hypot(hl, hw) / self.res)) + 1
        cx = int((rx - self.origin[0]) / self.res)
        cy = int((ry - self.origin[1]) / self.res)
        x0, x1 = max(0, cx - rad), min(self.n_cells, cx + rad + 1)
        y0, y1 = max(0, cy - rad), min(self.n_cells, cy + rad + 1)
        if x0 >= x1 or y0 >= y1:
            return
        yy, xx = np.ogrid[y0:y1, x0:x1]
        wx = self.origin[0] + (xx + 0.5) * self.res - rx
        wy = self.origin[1] + (yy + 0.5) * self.res - ry
        lx = c * wx + s * wy
        ly = -s * wx + c * wy
        self.driven[y0:y1, x0:x1] |= (np.abs(lx) <= hl) & (np.abs(ly) <= hw)

    def _paint(self, frame, a, b, mark, include_end):
        """frame[cells along a -> b] = max(., mark), per column; a, b are (3, k) arrays.
        b's own cell is skipped unless include_end. Same stepping as the C++ paint()."""
        if a.shape[1] == 0:
            return
        n, res, ox, oy = self.n_cells, self.res, self.origin[0], self.origin[1]
        bx = ((b[0] - ox) / res).astype(np.int64)
        by = ((b[1] - oy) / res).astype(np.int64)
        length = np.hypot(b[0] - a[0], b[1] - a[1])
        steps = np.maximum(1, np.ceil(length / (0.5 * res)).astype(np.int64))
        t = np.arange(int(steps.max()) + 1)[:, None]
        use = t <= steps[None, :]
        f = t / steps[None, :]
        gx = ((a[0] + f * (b[0] - a[0]) - ox) / res).astype(np.int64)
        gy = ((a[1] + f * (b[1] - a[1]) - oy) / res).astype(np.int64)
        use &= (gx >= 0) & (gx < n) & (gy >= 0) & (gy < n)
        if not include_end:
            use &= ~((gx == bx[None, :]) & (gy == by[None, :]))
        np.maximum.at(frame, (gy[use], gx[use]), mark)

    def _detect_shadow_drops(self, pts, ok, rot, cam, stamp_s, robot):
        """Drops the camera can't see into (see the C++ detect_shadow_drops).

        From above, a drop-off hides the ground just past its lip: along an image column
        the ground runs up to the lip, then jumps to floor far beyond it and lower down.
        Walk each column near -> far; a sample more than drop_lethal below the highest of
        the previous shadow_lookback samples marks the lip and the hidden strip (only
        within shadow_max_range of the camera). Marks last shadow_hold s, except within
        shadow_hold_radius of the robot (camera blind zone); ground seen continuous along
        a column (gap <= shadow_clear_gap, no drop) clears them at once.
        pts: (3, rows, cols) world points; ok: (rows, cols) valid mask.
        """
        n_rows, n_cols = ok.shape
        look = max(1, int(self.cfg['shadow_lookback']))
        drop = float(self.cfg['drop_lethal'])
        max_r2 = float(self.cfg['shadow_max_range']) ** 2
        gap2 = float(self.cfg['shadow_clear_gap']) ** 2
        until = stamp_s + float(self.cfg['shadow_hold'])
        frame = np.zeros(self.drop_until.shape, dtype=np.uint8)
        cols = np.arange(n_cols)
        # Last `look` valid rows per column, oldest first, right-aligned; -1 = empty.
        recent = np.full((look, n_cols), -1, dtype=np.int64)
        # Nearest ground first: the bottom row on an upright camera (image down points
        # down), the TOP row on the upside-down mount (see the C++ detect_shadow_drops).
        rows = range(n_rows - 1, -1, -1) if rot[2][1] < 0.0 else range(n_rows)
        for ri in rows:
            here = ok[ri]
            f = pts[:, ri, :]
            has = recent >= 0
            rz = np.where(has, pts[2][np.maximum(recent, 0), cols[None, :]], -np.inf)
            ref = recent[np.argmax(rz, axis=0), cols]  # first max = oldest, as in C++
            have_ref = here & has.any(axis=0)
            lip = pts[:, np.maximum(ref, 0), cols]
            drop_like = lip[2] - f[2] > drop
            in_range = (lip[0] - cam[0]) ** 2 + (lip[1] - cam[1]) ** 2 <= max_r2
            # Lip near the robot's own ground, or an object's top hides floor that reads
            # as a drop (see the C++ detect_shadow_drops).
            lip_max = float(self.cfg['shadow_lip_max_z'])
            lip_ok = (lip[2] <= lip_max) if lip_max >= 0.0 else np.ones_like(drop_like)
            dropped = have_ref & drop_like & in_range & lip_ok
            # Only a gap the lip can hide is a drop; mark at most shadow_paint_max past the
            # lip (2026-12-03; see the C++ detect_shadow_drops).
            tol = float(self.cfg['shadow_gap_tol'])
            hc = float(cam[2])
            paint = dropped.copy()
            if tol >= 0.0:
                d_lip = np.hypot(lip[0] - cam[0], lip[1] - cam[1])
                d_far = np.hypot(f[0] - cam[0], f[1] - cam[1])
                den = hc - lip[2]
                with np.errstate(divide='ignore', invalid='ignore'):
                    d_end = d_lip * (hc - f[2]) / den
                occluded = (den <= 0.02) | (
                    d_far <= d_end * (1.0 + tol) + float(self.cfg['shadow_gap_slack']))
                paint &= occluded
            end = f.copy()
            pmax = float(self.cfg['shadow_paint_max'])
            if pmax > 0.0:
                glen = np.hypot(f[0] - lip[0], f[1] - lip[1])
                k = np.where(glen > pmax, pmax / np.maximum(glen, 1e-9), 1.0)
                end = lip + (f - lip) * k[None, :]
            prev = pts[:, np.maximum(recent[-1], 0), cols]
            cont = have_ref & ~drop_like & ((f[0] - prev[0]) ** 2 + (f[1] - prev[1]) ** 2 <= gap2)
            self._paint(frame, lip[:, paint], end[:, paint], 2, False)
            self._paint(frame, prev[:, cont], f[:, cont], 1, True)
            # After a drop the far sample starts a new surface.
            recent[:, dropped] = -1
            push = here
            recent[:, push] = np.roll(recent[:, push], -1, axis=0)
            recent[-1, push] = ri

        # Keep live marks near the robot alive (blind zone); expired ones stay expired.
        rr = float(self.cfg['shadow_hold_radius'])
        if robot is not None and rr > 0.0:
            n, res = self.n_cells, self.res
            cx = int((robot[0] - self.origin[0]) / res)
            cy = int((robot[1] - self.origin[1]) / res)
            rad = int(math.ceil(rr / res))
            x0, x1 = max(0, cx - rad), min(n, cx + rad + 1)
            y0, y1 = max(0, cy - rad), min(n, cy + rad + 1)
            if x0 < x1 and y0 < y1:
                yy, xx = np.ogrid[y0:y1, x0:x1]
                wx = self.origin[0] + (xx + 0.5) * res - robot[0]
                wy = self.origin[1] + (yy + 0.5) * res - robot[1]
                u = self.drop_until[y0:y1, x0:x1]
                keep = (u > stamp_s) & (wx * wx + wy * wy <= rr * rr)
                # At most shadow_hold_max s after the last detection (< 0 = no limit).
                hmax = float(self.cfg['shadow_hold_max'])
                cap = (self.drop_seen[y0:y1, x0:x1] + hmax) if hmax >= 0.0 else until
                u[keep] = np.maximum(u[keep], np.minimum(until, cap)[keep]
                                     if hmax >= 0.0 else until)
        self.drop_until[frame == 2] = np.maximum(self.drop_until[frame == 2], until)
        self.drop_seen[frame == 2] = stamp_s
        self.drop_until[frame == 1] = 0.0
        self.drop_frame = frame

    def _ray_heights(self, world, cam):
        """Lowest height any camera ray passed over each cell at (inf = none).

        A ray that reached a point passed over every cell on the way at a known height, so
        an obstacle stored taller than that cannot be there. Samples every `resolution` of
        horizontal distance and stops clear_stop_distance short of the hit, where the ray
        is too close to the ground to say anything.
        """
        res = self.res
        dx, dy, dz = world[0] - cam[0], world[1] - cam[1], world[2] - cam[2]
        lh = np.hypot(dx, dy)
        reach = lh - float(self.cfg['clear_stop_distance'])
        ok = reach >= res
        ray_min = np.full(self.acc_n.shape, np.inf)
        if not ok.any():
            return ray_min
        dx, dy, dz, lh, reach = dx[ok], dy[ok], dz[ok], lh[ok], reach[ok]
        s = np.arange(1, int(np.floor(reach.max() / res)) + 1, dtype=np.float64) * res
        x = cam[0] + (dx / lh)[:, None] * s[None, :]
        y = cam[1] + (dy / lh)[:, None] * s[None, :]
        h = cam[2] + dz[:, None] * (s[None, :] / lh[:, None])
        gx = ((x - self.origin[0]) / res).astype(np.int32)
        gy = ((y - self.origin[1]) / res).astype(np.int32)
        m = ((s[None, :] <= reach[:, None]) & (gx >= 0) & (gx < self.n_cells)
             & (gy >= 0) & (gy < self.n_cells))
        np.minimum.at(ray_min, (gy[m], gx[m]), h[m])
        return ray_min

    def _recenter(self, rx, ry):
        """Scroll the grid so the robot stays near the middle, preserving overlap."""
        half = self.n_cells * self.res * 0.5
        # Snap to the cell lattice, otherwise every scroll resamples and blurs the map.
        ox = math.floor((rx - half) / self.res) * self.res
        oy = math.floor((ry - half) / self.res) * self.res

        if self.origin is None:
            self.origin = [ox, oy]
            return

        dx = int(round((ox - self.origin[0]) / self.res))
        dy = int(round((oy - self.origin[1]) / self.res))
        if dx == 0 and dy == 0:
            return

        for arr in (self.acc_n, self.acc_z, self.acc_z2, self.driven, self.disagree,
                    self.drop_until, self.drop_seen, self.last_view):
            arr[...] = np.roll(arr, (-dy, -dx), axis=(0, 1))
            # Zero wrapped cells so old terrain doesn't reappear.
            if dx > 0:
                arr[:, -dx:] = 0
            elif dx < 0:
                arr[:, :-dx] = 0
            if dy > 0:
                arr[-dy:, :] = 0
            elif dy < 0:
                arr[:-dy, :] = 0

        self.origin = [ox, oy]

    # -- main path -------------------------------------------------------------------

    def _on_depth(self, msg):
        if self.k is None:
            self._warn_once('noinfo', 'waiting for depth/camera_info')
            return
        self.camera_frame = msg.header.frame_id

        if self.row_band is None:
            self.row_band = self._compute_row_band(msg.height)
            if self.row_band is None:
                self._warn_once(
                    'noband',
                    'no image rows see ground inside the ROI. Either TF to '
                    f'{self.cfg["robot_frame"]} is not available yet, or the camera '
                    'pitch/height put the ground outside roi_min_range..roi_max_range.')
                return
            # Raised-surface rows densely (they land far apart near the horizon),
            # flat-ground rows every pixel_stride.
            lo, hi, g0 = self.row_band
            self.sample_rows = np.concatenate([
                np.arange(lo, g0, max(1, int(self.cfg['raised_row_stride']))),
                np.arange(g0, hi + 1, int(self.cfg['pixel_stride']))]).astype(np.int64)
            self.get_logger().info(
                f'ground occupies rows {lo}-{hi} of {msg.height} (raised surfaces only '
                f'above row {g0}); reading {len(self.sample_rows)} rows; ignoring the rest')

        depth = self._decode(msg)
        if depth is None:
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.cfg['global_frame'], self.camera_frame,
                msg.header.stamp, rclpy.duration.Duration(seconds=0.05))
        except Exception as exc:
            self._warn_once('notf', f'no transform to {self.cfg["global_frame"]}: {exc}')
            return
        rot, trans = _tf_to_rt(tf)
        if self.cfg['use_imu_attitude']:
            rot = self._attitude_correct(rot, msg.header.stamp)

        stride = int(self.cfg['pixel_stride'])
        # Only read rows that can contain ground (or a raised surface, see sample_rows).
        sub = depth[self.sample_rows, ::stride]
        vs = self.sample_rows.astype(np.float32)
        us = np.arange(0, depth.shape[1], stride, dtype=np.float32)
        uu, vv = np.meshgrid(us, vs)

        valid = np.isfinite(sub) & (sub > self.cfg['depth_min']) & (sub < self.cfg['depth_max'])
        if not valid.any():
            return

        z = sub[valid]
        fx, fy, cx, cy = self.k
        pts = np.stack([
            (uu[valid] - cx) * z / fx,
            (vv[valid] - cy) * z / fy,
            z,
        ])
        world = _matmul(rot, pts) + trans[:, None]

        self._recenter(trans[0], trans[1])
        robot = None     # (x, y, yaw) in global_frame
        try:
            rb = self.tf_buffer.lookup_transform(
                self.cfg['global_frame'], self.cfg['robot_frame'], rclpy.time.Time())
            q = rb.transform.rotation
            robot = (rb.transform.translation.x, rb.transform.translation.y,
                     math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        except Exception:
            pass
        if self.cfg['clear_driven'] and robot is not None:
            self._mark_driven(*robot)
        if self.cfg['shadow_drop']:
            cols_pts = np.zeros((3,) + valid.shape)
            cols_pts[:, valid] = world
            stamp_s = (msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec) / 1e9
            self._detect_shadow_drops(cols_pts, valid, rot, trans, stamp_s, robot)

        # Decay before adding this frame's evidence, so old observations fade.
        d = float(self.cfg['decay'])
        self.acc_n *= d
        self.acc_z *= d
        self.acc_z2 *= d

        gx = ((world[0] - self.origin[0]) / self.res).astype(np.int32)
        gy = ((world[1] - self.origin[1]) / self.res).astype(np.int32)
        inside = (gx >= 0) & (gx < self.n_cells) & (gy >= 0) & (gy < self.n_cells)
        if not inside.any():
            return
        gx, gy, wz = gx[inside], gy[inside], world[2][inside].astype(np.float32)

        # Flat index + bincount is the whole accumulation: one pass, no Python loop.
        flat = gy * self.n_cells + gx
        size = self.n_cells * self.n_cells
        shape = self.acc_n.shape
        n_new = np.bincount(flat, minlength=size).reshape(shape)
        z_new = np.bincount(flat, weights=wz, minlength=size).reshape(shape)
        z2_new = np.bincount(flat, weights=wz * wz, minlength=size).reshape(shape)

        # Evidence that keeps contradicting a cell's history replaces it, so a person or box
        # that moved clears (or appears) in change_frames frames instead of fading over
        # seconds. Two kinds: this frame's points in the cell average elsewhere
        # (change_threshold), or a ray passed over the cell below its stored height
        # (clear_margin) -- the only evidence for cells the sparse sampling never hits.
        # Agreeing evidence keeps averaging, which suppresses depth noise. Consecutive
        # frames, not one, so a single edge pixel can't wipe a real obstacle.
        thresh = float(self.cfg['change_threshold'])
        margin = float(self.cfg['clear_margin'])
        if thresh > 0.0 or margin > 0.0:
            seen = n_new > 0
            hist_ok = self.acc_n >= float(self.cfg['min_points_per_cell'])
            with np.errstate(invalid='ignore', divide='ignore'):
                hist_mean = self.acc_z / np.maximum(self.acc_n, 1e-6)
                differs = np.zeros(seen.shape, dtype=bool)
                if thresh > 0.0:
                    differs |= seen & hist_ok & (
                        np.abs(z_new / np.maximum(n_new, 1) - hist_mean) > thresh)
                if margin > 0.0:
                    differs |= hist_ok & (hist_mean > self._ray_heights(world, trans) + margin)
            self.disagree[seen & ~differs] = 0
            self.disagree[differs] = np.minimum(self.disagree[differs], 254) + 1
            changed = self.disagree >= int(self.cfg['change_frames'])
            self.acc_n[changed] = 0.0
            self.acc_z[changed] = 0.0
            self.acc_z2[changed] = 0.0
            self.disagree[changed] = 0

        self.acc_n += n_new
        self.acc_z += z_new
        self.acc_z2 += z2_new

        if self.cfg['forget_unseen']:
            stamp_s = (msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec) / 1e9
            self._forget_unseen(rot, trans, stamp_s, robot, depth, n_new > 0)

    # -- forgetting ------------------------------------------------------------------

    def _keep_mask(self, robot):
        """Keep zone: the strip ahead of the bumper (camera blind zone, where the rover is
        about to drive) plus the circle it sweeps turning in place. None = whole grid."""
        if robot is None:
            return np.ones(self.acc_n.shape, dtype=bool)
        c = self.cfg
        centres = (np.arange(self.n_cells) + 0.5) * self.res
        dx = (self.origin[0] + centres)[None, :] - robot[0]
        dy = (self.origin[1] + centres)[:, None] - robot[1]
        co, si = math.cos(robot[2]), math.sin(robot[2])
        lx = co * dx + si * dy
        ly = -si * dx + co * dy
        strip = (lx >= 0.0) & (lx <= c['keep_ahead']) & (np.abs(ly) <= c['keep_half_width'])
        return strip | (lx * lx + ly * ly <= c['keep_radius'] ** 2)

    def _forget(self, mask, keep_drop):
        self.acc_n[mask] = 0.0
        self.acc_z[mask] = 0.0
        self.acc_z2[mask] = 0.0
        self.disagree[mask] = 0
        if not keep_drop:
            self.drop_until[mask] = 0.0

    def _forget_unseen(self, rot, cam, stamp_s, robot, depth, got_points):
        """Forget what the camera can no longer see.

        Out of view a cell gets no new evidence, so decay alone held a seen obstacle lethal
        for ~30-45 s after the rover turned away or drove past it (field run 2026-11-14).
        A cell out of view is forgotten (back to unknown, so the lidar layer underneath
        decides) forget_after s after it was last seen. The keep zone (_keep_mask) keeps
        its memory for keep_hold s instead: the lidar can't see low obstacles there either.
        Shadow-drop marks in the keep zone are left to _detect_shadow_drops' own hold.

        In view = got points or a drop-scan paint this frame, or the cell centre (at its
        stored height) projects into the image rows this node reads, within depth range,
        onto a pixel with a depth reading within view_depth_window px (< 0 skips that
        check; see the C++ forget_unseen).
        """
        if self.origin is None or self.row_band is None:
            return
        c = self.cfg
        mem = (self.acc_n > 0.0) | (self.disagree > 0) | (self.drop_until > stamp_s)
        if not mem.any():
            return
        seen = got_points | (self.drop_frame != 0)
        test = mem & ~seen
        if test.any():
            yy, xx = np.nonzero(test)
            wx = self.origin[0] + (xx + 0.5) * self.res
            wy = self.origin[1] + (yy + 0.5) * self.res
            n = self.acc_n[yy, xx].astype(np.float64)
            wz = np.where(n > 1e-3, self.acc_z[yy, xx] / np.maximum(n, 1e-3), 0.0)
            d = np.stack([wx - cam[0], wy - cam[1], wz - cam[2]])
            pc = _matmul(np.asarray(rot).T, d)          # optical frame: R^T d
            fx, fy, cx, cy = self.k
            with np.errstate(divide='ignore', invalid='ignore'):
                u = fx * pc[0] / pc[2] + cx
                v = fy * pc[1] / pc[2] + cy
            height, width = depth.shape
            vis = ((pc[2] > c['depth_min']) & (pc[2] < c['depth_max'])
                   & (u >= 0.0) & (u < width)
                   & (v >= self.row_band[0]) & (v <= self.row_band[1]))
            win = int(c['view_depth_window'])
            if win >= 0 and vis.any():
                good = np.isfinite(depth) & (depth > c['depth_min']) & (depth < c['depth_max'])
                if win > 0:
                    good = ndimage.maximum_filter(good, size=2 * win + 1, mode='constant')
                ui = np.clip(u[vis].astype(np.int64), 0, width - 1)
                vi = np.clip(v[vis].astype(np.int64), 0, height - 1)
                vis[np.nonzero(vis)[0][~good[vi, ui]]] = False
            seen[yy[vis], xx[vis]] = True
        self.last_view[mem & seen] = stamp_s

        out = mem & ~seen
        if not out.any():
            return
        keep = self._keep_mask(robot)
        age = stamp_s - self.last_view
        for zone, hold, keep_drop in ((keep, c['keep_hold'], True),
                                      (~keep, c['forget_after'], False)):
            if hold >= 0.0:
                self._forget(out & zone & (age > hold), keep_drop)

    def _on_clear(self, request, response):
        """~/clear: forget everything outside the keep zone now. Inside it the camera
        can't re-check, so those cells keep their keep_hold (a clear is what a stuck rover
        asks for, and a stuck rover is usually nose-up to something real)."""
        if self.origin is None:
            return response
        robot = None
        try:
            rb = self.tf_buffer.lookup_transform(
                self.cfg['global_frame'], self.cfg['robot_frame'], rclpy.time.Time())
            q = rb.transform.rotation
            robot = (rb.transform.translation.x, rb.transform.translation.y,
                     math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        except Exception:
            pass
        mem = (self.acc_n > 0.0) | (self.disagree > 0) | (self.drop_until > 0.0)
        mask = mem & ~self._keep_mask(robot) if robot is not None else mem
        self._forget(mask, False)
        self.get_logger().info(
            f'clear: forgot {int(mask.sum())} cells'
            + (' (keep zone kept)' if robot is not None
               else ' (no robot pose: keep zone not applied)'))
        return response

    # -- classification --------------------------------------------------------------

    def _classify(self):
        n = self.acc_n
        observed = n >= float(self.cfg['min_points_per_cell'])
        if not observed.any():
            return None

        with np.errstate(invalid='ignore', divide='ignore'):
            mean = np.where(observed, self.acc_z / np.maximum(n, 1e-6), np.nan)
            var = np.where(observed, self.acc_z2 / np.maximum(n, 1e-6) - mean * mean, 0.0)
        rough = np.sqrt(np.clip(var, 0.0, None))

        # Unobserved cells must be invisible to the filters (+/-BIG, count-normalised),
        # not filled with a value, or ramps read as steps.
        BIG = np.float32(1e6)
        obsf = observed.astype(np.float32)
        meanf = np.where(observed, mean, 0.0).astype(np.float32)
        self.heights = np.where(observed, meanf, np.nan).astype(np.float32)

        # Step uses a small window, slope a smoothed larger one, so ramps aren't steps.
        sw = int(self.cfg['step_window'])
        low = ndimage.minimum_filter(
            np.where(observed, meanf, BIG), size=sw, mode='nearest')
        high = ndimage.maximum_filter(
            np.where(observed, meanf, -BIG), size=sw, mode='nearest')

        step_up = np.where(observed, meanf - low, 0.0)      # positive discontinuity
        step_down = np.where(observed, high - meanf, 0.0)   # drop-off below local ground

        # Mean of observed cells only; den = observed fraction.
        lw = int(self.cfg['slope_window'])
        num = ndimage.uniform_filter(meanf, size=lw, mode='nearest')
        den = ndimage.uniform_filter(obsf, size=lw, mode='nearest')
        smooth = np.where(den > 1e-6, num / np.maximum(den, 1e-6), 0.0)
        gy, gx = np.gradient(smooth, self.res)
        slope = np.arctan(np.hypot(gx, gy))
        # A gradient computed across mostly-empty neighbourhood is noise, not terrain.
        slope = np.where(den >= float(self.cfg['min_slope_support']), slope, 0.0)

        cost = np.zeros_like(meanf, dtype=np.float32)
        np.maximum(cost, _grade(step_up, self.cfg['step_warn'], self.cfg['step_lethal']), cost)
        np.maximum(cost, _grade(slope, self.cfg['slope_warn'], self.cfg['slope_lethal']), cost)
        np.maximum(cost, _grade(step_down, self.cfg['drop_warn'], self.cfg['drop_lethal']), cost)
        # Roughness is graded only, never lethal.
        rough_cost = _grade(rough, self.cfg['rough_warn'], self.cfg['rough_max'])
        rough_cost = rough_cost * (float(self.cfg['rough_max_cost']) / 100.0)
        np.maximum(cost, rough_cost, cost)

        lethal = (
            (step_up >= self.cfg['step_lethal'])
            | (slope >= self.cfg['slope_lethal'])
            | (step_down >= self.cfg['drop_lethal'])
        ) & (n >= float(self.cfg['min_points_for_lethal']))

        # Scale non-lethal cost by confidence.
        conf = np.clip(n / float(self.cfg['full_confidence_points']), 0.0, 1.0)
        out = np.clip(cost * conf * 100.0, 0, 99).astype(np.int8)
        out[lethal] = int(self.cfg['lethal_cost'])
        out[~observed] = -1

        # Hidden drop-off (_detect_shadow_drops), whether or not the cell has points.
        if self.cfg['shadow_drop']:
            out[self.drop_until > self.publish_time] = int(self.cfg['lethal_cost'])

        # Driven ground overrides everything (see _mark_driven).
        if self.cfg['clear_driven']:
            out[self.driven] = 0
        return out

    def _publish(self):
        want_grid = self.grid_pub.get_subscription_count() > 0
        want_heights = self.heights_pub.get_subscription_count() > 0
        if not (want_grid or want_heights):
            return
        if self.origin is None:
            if want_grid:
                self._publish_unknown()
            return
        self.publish_time = self.get_clock().now().nanoseconds / 1e9
        data = self._classify()
        if data is None:
            return

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cfg['global_frame']
        msg.info.resolution = self.res
        msg.info.width = self.n_cells
        msg.info.height = self.n_cells
        msg.info.origin.position.x = self.origin[0]
        msg.info.origin.position.y = self.origin[1]
        msg.info.origin.orientation.w = 1.0
        # array.array skips the per-element validation a list gets (~5.7 ms -> 0.1 ms).
        msg.data = array.array('b', data.tobytes())
        if want_heights:
            hm = TerrainMap()
            hm.header = msg.header
            hm.resolution = msg.info.resolution
            hm.origin_x, hm.origin_y = float(self.origin[0]), float(self.origin[1])
            hm.width = hm.height = self.n_cells
            hm.ground_z = array.array('f', self.heights.tobytes())
            hm.cost = msg.data
            self.heights_pub.publish(hm)
        if want_grid:
            self.grid_pub.publish(msg)

    def _publish_unknown(self):
        """Publish an all-unknown grid until depth arrives; otherwise the StaticLayer
        never goes current and the controller aborts every goal.
        """
        try:
            tf = self.tf_buffer.lookup_transform(
                self.cfg['global_frame'], self.cfg['robot_frame'], rclpy.time.Time())
        except Exception:
            return      # no odom yet; the costmap cannot be current without it anyway
        if self._unknown is None:
            self._unknown = array.array('b', [-1]) * (self.n_cells * self.n_cells)
        half = self.n_cells * self.res * 0.5
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.cfg['global_frame']
        msg.info.resolution = self.res
        msg.info.width = self.n_cells
        msg.info.height = self.n_cells
        msg.info.origin.position.x = tf.transform.translation.x - half
        msg.info.origin.position.y = tf.transform.translation.y - half
        msg.info.origin.orientation.w = 1.0
        msg.data = self._unknown
        self.grid_pub.publish(msg)


def main():
    rclpy.init()
    node = TerrainNode()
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
