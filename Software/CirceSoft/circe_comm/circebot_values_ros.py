#!/usr/bin/env python3
"""
circebot_values_ros.py - the values module that talks to CIRCE's real ROS 2 stack.

circebot_comm.py owns the WebSocket, sequence numbers, timestamps and RTT.  It loads this module:

    ros2 run circe_comm circebot_comm.py --url ws://<laptop>:8000/ws --hz 20

Same hooks as circebot_values.py:  add_arguments(ap), create(args)
Same robot object interface:       handle_command(msg), update(dt), fill_telemetry(m), summary()

Data flow
    ROS topics --(callbacks, background thread)--> RobotState --fill_telemetry()--> protobuf
    protobuf command --handle_command()--> RosIO.publish_*() --> ROS topics / Nav2

What changed from the test version (CommROSTest/circebot_values_ros.py), which talked to fake_robot_node.py:
  * TOPICS holds CIRCE's real topic names.  The /circe/* topics only the fake robot had are gone.
  * Position and heading come from TF (map -> base_link, i.e. SLAM), not from the /odom message, so they are
    in the same frame as the waypoints.  /odometry/filtered still gives the velocity.
  * The fake robot drove the path itself.  The real one has Nav2, so load_path / load_next / start / publish_stop
    hand the waypoints to Nav2 (nav.py), and the navigation status, path id and waypoint id come back from there.
  * Battery is two packs from the Teensy BMS; cable status is worked out from the spool command and the e-stop.
  * The robot's error code comes from /diagnostics (errors.py), where circe_diagnostics reports CIRCE's codes.
  * fill_telemetry also fills the fields added to the proto for the real robot (numbers 30 and up).

Load, then start (new):
  * next_position / planned_path only LOAD waypoints (navigation_status READY, loaded_path_id and
    loaded_waypoint_count in the telemetry).  The rover moves when it gets a `start` command.
  * every load / start / stop is answered in telemetry.last_command, with the reason if it was refused.
Cable laying is the robot's decision (CableController below); CirceSoft's cable command is ignored.

Conventions handled here (ROS REP-103/105  vs  the simulator's conventions):
  * ROS yaw is CCW from +X (east). Simulator/proto heading is 0 = +Y (north), clockwise
    -> heading_deg = (90 - yaw_deg) mod 360
  * nav_msgs/Odometry twist is in the child (body) frame; the simulator reports world-frame
    velocity -> rotated by yaw here
  * sensor_msgs/BatteryState.percentage is 0..1 -> multiplied by 100
"""
import atexit
import logging
import math
import queue
import threading
import time

from . import nav as navigation
from .pb import up    # uplink:   CirceBot  -> CirceSoft (the downlink, `down`, is handled in handle_command)

log = logging.getLogger("circebot_values_ros")

# --------------------------------------------------------------------------------------
# Topic contract.  Types in comments.  Edit these (or use --topic key=/name) if a name changes.
# --------------------------------------------------------------------------------------
TOPICS = {
    # robot -> bridge (telemetry)
    "odom":              "/odometry/filtered",           # nav_msgs/Odometry (EKF; only the velocity is used)
    "fix":               "/gps/fix",                     # sensor_msgs/NavSatFix (status.status >= 0 == valid fix)
    "gps_enabled":       "/gps/enabled",                 # std_msgs/Bool, latched: the GPS switch (not published yet)
    "battery_0":         "/battery/bms_0",               # sensor_msgs/BatteryState (percentage 0..1)
    "battery_1":         "/battery/bms_1",               # sensor_msgs/BatteryState (percentage 0..1)
    "cable_remaining":   "/spool/cable_remaining",       # std_msgs/Float32
    "teensy_estop":      "/teensy/estop",                # std_msgs/Bool, latched
    "soft_estop":        "/soft_estop/status",           # std_msgs/Bool, latched
    "diagnostics":       "/diagnostics",                 # diagnostic_msgs/DiagnosticArray (CIRCE error codes)
    "diagnostics_level": "/diagnostics_toplevel_state",  # diagnostic_msgs/DiagnosticStatus
    # bridge -> robot (commands)
    "cable_cmd":         "/spool/cmd",                   # std_msgs/Bool   true = dispense (also read back)
    "gps_reference":     "/circe/gps_reference",         # sensor_msgs/NavSatFix (NO_FIX status == invalid)
    "nav_action":        "navigate_to_pose",             # Nav2 action that takes the waypoints (not a topic)
}

# How long the map frame may be missing after start-up before the fallback frame is used.
FALLBACK_AFTER_S = 5.0

GPS_SUBSYSTEM = 0xB  # upper hex digit of the CIRCE GPS error codes

CABLE_REFRESH_S = 1.0        # a spool that is ON is told so again this often
CABLE_MIN_SPEED_MPS = 0.05   # the spool starts once the rover is really moving

# Upper hex digit of a CIRCE error code (its subsystem) -> the closest RobotErrorCode.
LEGACY_BY_SUBSYSTEM = {
    0x3: up.ERROR_MOTOR_FAILURE,
    0x5: up.ERROR_NAVIGATION_FAILED,
    0x7: up.ERROR_COMMUNICATION_FAILURE,
    0x9: up.ERROR_CABLE_DISPENSER,
    0xA: up.ERROR_LOW_BATTERY,
    GPS_SUBSYSTEM: up.ERROR_GPS_UNAVAILABLE,
}


# --------------------------------------------------------------------------------------
# Pure helpers (no ROS needed)
# --------------------------------------------------------------------------------------
def yaw_from_quat(x, y, z, w):
    """Yaw (rad, CCW from +X) from a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_heading_deg(yaw_rad):
    """ROS yaw (CCW from east) -> project heading (0 = north, clockwise)."""
    return (90.0 - math.degrees(yaw_rad)) % 360.0


def body_to_world(vx, vy, vz, yaw_rad):
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return vx * c - vy * s, vx * s + vy * c, vz


def _finite(v, default=0.0):
    return v if isinstance(v, (int, float)) and math.isfinite(v) else default


def pick_battery(packs):
    """
    Choose the pack to report: the emptiest one with a usable reading.

    packs: iterable of (percent, volts, present, fresh).  Returns (percent, volts, valid);
    valid is False when no pack has a reading, so "no data" is never shown as 0 %.
    """
    best = None
    for percent, volts, present, fresh in packs:
        if not (present and fresh) or _finite(percent, None) is None:  # the BMS sends NaN when unknown
            continue
        if best is None or percent < best[0]:
            best = (percent, volts)
    if best is None:
        return 0.0, 0.0, False
    return max(0.0, min(100.0, best[0])), _finite(best[1]), True


def cable_status(cable_m, cable_fresh, cable_cmd, estop):
    """Cable dispenser status, worked out here until the Teensy reports the spool state itself."""
    if not cable_fresh:
        return up.CABLE_STATUS_UNKNOWN
    if estop or cable_m <= 0.0:
        return up.CABLE_DISPENSE_FAULT  # an e-stop disables the spool; or the spool is empty
    if cable_cmd:
        return up.CABLE_DISPENSING
    return up.CABLE_NOT_DISPENSING


def legacy_error_for(code):
    """CIRCE error code (0x00-0xFF) -> the closest value of the short RobotErrorCode enum."""
    return LEGACY_BY_SUBSYSTEM.get(int(code) >> 4, up.ERROR_UNKNOWN)


def want_cable(active, speed_mps, estop, cable_fresh, cable_left_m, was_on, reserve_m,
               min_speed_mps=CABLE_MIN_SPEED_MPS):
    """
    Should the spool be dispensing?  The robot decides; CirceSoft does not.

    ON  once a mission is running and the rover is moving, and it stays on through short pauses
        (waypoint hand-off, a Nav2 recovery) so the cable does not stop mid-run.
    OFF whenever no mission is running, the e-stop is latched, the spool reading is stale
        (cannot tell how much is left), or only the reserve is left.
    """
    if not active or estop or not cable_fresh or cable_left_m <= reserve_m:
        return False
    return bool(was_on) or speed_mps >= min_speed_mps


class CableController:
    """Turns want_cable() into /spool/cmd messages: on change, and refreshed while ON."""

    def __init__(self, reserve_m=1.0, refresh_s=CABLE_REFRESH_S, min_speed_mps=CABLE_MIN_SPEED_MPS,
                 clock=time.monotonic):
        self.reserve_m, self.refresh_s, self.min_speed_mps = reserve_m, refresh_s, min_speed_mps
        self._clock = clock
        self.on = None               # None until the first update: the first one always publishes (OFF)
        self._last_pub = 0.0

    def reserve_reached(self, active, cable_fresh, cable_left_m):
        """A running mission has used all the cable it may: the caller should stop it."""
        return bool(active and cable_fresh and cable_left_m <= self.reserve_m)

    def update(self, active, speed_mps, estop, cable_fresh, cable_left_m):
        """Return (publish, on)."""
        on = want_cable(active, speed_mps, estop, cable_fresh, cable_left_m, bool(self.on),
                        self.reserve_m, self.min_speed_mps)
        now = self._clock()
        publish = on != self.on or (on and now - self._last_pub >= self.refresh_s)
        if publish:
            self._last_pub = now
        self.on = on
        return publish, on


# --------------------------------------------------------------------------------------
# Latest-value store.  ROS callbacks write; fill_telemetry reads.
# --------------------------------------------------------------------------------------
class RobotState:
    def __init__(self, clock=time.monotonic):
        self.lock = threading.Lock()
        self._clock = clock
        self._seen = {}
        self.x = self.y = self.z = 0.0
        self.vx_b = self.vy_b = self.vz_b = 0.0  # body frame, as the EKF reports it
        self.yaw = 0.0                           # rad, CCW from +X
        self.heading = 0.0
        self.frame = ""                          # frame the position is in
        self.lat = self.lon = self.alt = 0.0
        self.gps_ever = False                    # a fix was received at least once (lat/lon are real)
        self.gps_fix = False
        self.gps_enabled = None                  # None until the GPS switch state is published
        self.packs = {}                          # battery pack index -> (percent, volts, present)
        self.cable = 0.0
        self.cable_cmd = None                    # last /spool/cmd seen; None = never
        self.teensy_estop = False
        self.soft_estop = False
        self.nav = navigation.IDLE_SNAPSHOT      # status, path id, waypoint ids, progress (nav.py)
        self.errors = ()                         # active CIRCE errors, worst first (errors.py)
        self.diag_level = None                   # None until the diagnostics aggregator reports
        self.heard = False                       # its age = time since CirceSoft was last heard
        self.last_command = None                 # (command sequence, name, accepted, reason) or None

    def _touch(self, key):
        self._seen[key] = self._clock()

    def age(self, key):
        t = self._seen.get(key)
        return None if t is None else self._clock() - t

    def fresh(self, key, max_age_s):
        age = self.age(key)
        return age is not None and age <= max_age_s

    # setters take plain numbers so ROS message types stay inside RosIO
    def set_pose(self, x, y, z, qx, qy, qz, qw, frame):
        yaw = yaw_from_quat(qx, qy, qz, qw)
        with self.lock:
            self.x, self.y, self.z = x, y, z
            self.yaw = yaw
            self.heading = yaw_to_heading_deg(yaw)
            self.frame = frame
            self._touch("pose")

    def set_velocity(self, vx_b, vy_b, vz_b):
        with self.lock:
            self.vx_b, self.vy_b, self.vz_b = _finite(vx_b), _finite(vy_b), _finite(vz_b)
            self._touch("odom")

    def set_fix(self, lat, lon, alt, valid):
        ok = bool(valid) and _finite(lat, None) is not None and _finite(lon, None) is not None
        with self.lock:
            if ok:  # a reading without a fix keeps the last good position (the Teensy sends NaN)
                self.lat, self.lon, self.alt = lat, lon, _finite(alt)
                self.gps_ever = True
                self._touch("fix_good")
            self.gps_fix = ok
            self._touch("fix")

    def set_battery(self, index, frac, volts, present=True):
        with self.lock:  # frac may be NaN (drivers publish NaN when unknown); pick_battery skips it
            self.packs[index] = (frac * 100.0, volts, bool(present))
            self._touch("battery_%d" % index)

    def set_value(self, attr, value):
        with self.lock:
            setattr(self, attr, value)
            self._touch(attr)


# --------------------------------------------------------------------------------------
# ROS 2 I/O.  rclpy is imported lazily so everything above/below can be tested without ROS.
# --------------------------------------------------------------------------------------
class RosIO:
    def __init__(self, state, topics, frame_id="map", node_name="circebot_bridge", fallback_frame="odom",
                 base_frame="base_link", stale_s=1.0, leg_max=10.0, handoff=3.0, link_timeout_s=2.0,
                 on_link_loss="continue", sensor_stale_s=3.0, cable_reserve_m=1.0):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import BatteryState, NavSatFix
        from std_msgs.msg import Bool, Float32
        from tf2_ros import Buffer, TransformListener

        from .errors import ErrorTracker, level_int

        self._rclpy = rclpy
        self._msg = dict(NavSatFix=NavSatFix, Bool=Bool)
        self.state = state
        self.frame_id, self.fallback_frame, self.base_frame = frame_id, fallback_frame, base_frame
        self.stale_s, self.link_timeout_s, self.on_link_loss = stale_s, link_timeout_s, on_link_loss
        self.sensor_stale_s = sensor_stale_s
        self.cable = CableController(reserve_m=cable_reserve_m)
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(node_name)
        t = topics

        # Telemetry in.  Best-effort QoS can receive from BOTH best-effort and reliable publishers.
        sd = qos_profile_sensor_data
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.errors = ErrorTracker()

        def on_odom(m):
            v = m.twist.twist.linear
            state.set_velocity(v.x, v.y, v.z)

        def on_fix(m):
            state.set_fix(m.latitude, m.longitude, m.altitude, m.status.status >= 0)

        def on_battery(index):
            return lambda m: state.set_battery(index, m.percentage, m.voltage, m.present)

        def on_diagnostics(m):
            for status in m.status:
                self.errors.update(status.name, status.level, status.message,
                                   {kv.key: kv.value for kv in status.values})

        def flag(attr):
            return lambda m: state.set_value(attr, bool(m.data))

        sub = self.node.create_subscription
        sub(Odometry, t["odom"], on_odom, sd)
        sub(NavSatFix, t["fix"], on_fix, sd)
        sub(Bool, t["gps_enabled"], flag("gps_enabled"), latched)
        sub(BatteryState, t["battery_0"], on_battery(0), sd)
        sub(BatteryState, t["battery_1"], on_battery(1), sd)
        sub(Float32, t["cable_remaining"], lambda m: state.set_value("cable", float(m.data)), sd)
        sub(Bool, t["cable_cmd"], flag("cable_cmd"), 10)
        sub(Bool, t["teensy_estop"], flag("teensy_estop"), latched)
        sub(Bool, t["soft_estop"], flag("soft_estop"), latched)
        sub(DiagnosticArray, t["diagnostics"], on_diagnostics, 10)
        sub(DiagnosticStatus, t["diagnostics_level"],
            lambda m: state.set_value("diag_level", level_int(m.level)), sd)

        # Commands out.  The GPS reference is "latched" so a node that starts late still gets it.
        pub = self.node.create_publisher
        self.pub_gps = pub(NavSatFix, t["gps_reference"], latched)
        self.pub_cable = pub(Bool, t["cable_cmd"], 10)

        # Position: TF instead of the /odom message, so it is in the waypoints' frame.
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self.node)
        self._map_seen = False
        self._pose_frame = None
        self._started = time.monotonic()

        # Waypoints: the fake robot listened on /circe/planned_path etc.; the real one has Nav2.
        # Commands arrive on the WebSocket thread and are carried out on the ROS thread.
        self.nav = navigation.Nav2Runner(self.node, action_name=t["nav_action"], goal_frame=frame_id,
                                         leg_max=leg_max, handoff=handoff, log=log.info)
        self._commands = queue.Queue()
        self.node.create_timer(0.02, self._run_commands)
        self.node.create_timer(0.05, self._tick)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True, name="rclpy-spin")
        self._closed = False
        self._cable_logged = None
        self._thread.start()
        atexit.register(self.close)
        log.info("ROS 2 node '%s' up (frame_id=%s, waypoint legs <= %g m)", node_name, frame_id, leg_max)

    def _spin(self):
        try:
            self._executor.spin()
        except Exception:
            if self._rclpy.ok():  # not just the normal shutdown
                log.exception("the ROS thread stopped; telemetry will go stale")

    # ---- position (ROS thread) ----------------------------------------------
    def _lookup(self, frame):
        """(x, y, z, quaternion) of the robot in `frame`, or None if TF has nothing recent."""
        rclpy = self._rclpy
        try:
            t = self._tf.lookup_transform(frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None
        stamp = rclpy.time.Time.from_msg(t.header.stamp)
        if stamp.nanoseconds:
            age = (self.node.get_clock().now() - stamp).nanoseconds * 1e-9
            if abs(age) > self.stale_s:
                return None
        p, q = t.transform.translation, t.transform.rotation
        return p.x, p.y, p.z, q.x, q.y, q.z, q.w

    def _update_pose(self):
        """Store the robot pose.  Returns its (x, y) in frame_id for Nav2, or None."""
        frame = self.frame_id
        pose = self._lookup(frame)
        if pose is not None:
            self._map_seen = True
        elif (not self._map_seen and self.fallback_frame
              and time.monotonic() - self._started > FALLBACK_AFTER_S):
            # Only until the map first appears: the two frames drift apart, and jumping between
            # them would look like the rover teleporting.
            frame = self.fallback_frame
            pose = self._lookup(frame)
        if pose is None:
            return None
        if frame != self._pose_frame:
            self._pose_frame = frame
            if frame == self.frame_id:
                log.info("reporting the robot position in '%s'", frame)
            else:
                log.warning("no '%s' frame (is SLAM running?); reporting the robot position in '%s' "
                            "until it appears", self.frame_id, frame)
        self.state.set_pose(*pose, frame)
        return (pose[0], pose[1]) if frame == self.frame_id else None

    def _tick(self):
        mission = self.nav.mission
        mission.tick(self._update_pose())
        silence = self.state.age("heard")
        if (self.on_link_loss == "cancel" and mission.active
                and silence is not None and silence > self.link_timeout_s):
            mission.stop("lost the link to CirceSoft")
        self._drive_cable(mission)
        self.state.set_value("nav", mission.snapshot())
        self.state.set_value("errors", self.errors.active())

    # ---- commands (called from the WebSocket thread) ---------------------------
    def _run_commands(self):
        while True:
            try:
                job = self._commands.get_nowait()
            except queue.Empty:
                return
            try:
                job()
            except Exception:
                log.exception("a navigation command failed")

    # Each command reports (accepted, reason) through `report`, which ends up in telemetry.last_command.
    def load_path(self, p, report):
        path_id = int(p.path_id)
        waypoints = [(int(w.waypoint_id), w.x_m, w.y_m) for w in p.waypoints]  # ids from the command
        self._commands.put(lambda: report(*self.nav.mission.load_path(path_id, waypoints)))

    def load_next(self, w, report):
        wp_id, x, y = int(w.waypoint_id), w.x_m, w.y_m
        self._commands.put(lambda: report(*self.nav.mission.load_single(wp_id, x, y)))

    def start(self, path_id, report):
        """Start what is loaded, if the rover is in a state to drive."""
        def job():
            s = self.state
            with s.lock:
                estop = bool(s.teensy_estop or s.soft_estop)
            if estop:
                report(False, "e-stop is engaged")
            elif self._pose_frame != self.frame_id or not s.fresh("pose", self.stale_s):
                report(False, "no robot position in '%s' (is SLAM running?)" % self.frame_id)
            elif not self.nav.ready():
                report(False, "Nav2 is not running (no navigate_to_pose action server)")
            else:
                report(*self.nav.mission.start(path_id))
        self._commands.put(job)

    def publish_gps_reference(self, g):
        m = self._msg["NavSatFix"]()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = "gps"
        m.latitude, m.longitude, m.altitude = g.latitude_deg, g.longitude_deg, g.altitude_m
        m.status.status = 0 if g.valid else -1   # STATUS_FIX / STATUS_NO_FIX
        self.pub_gps.publish(m)

    def publish_stop(self, reason, report=None):
        def job():
            self.nav.mission.stop(reason)
            if report is not None:
                report(True, "")
        self._commands.put(job)

    # ---- cable laying: decided here, never by CirceSoft (ROS thread) -----------------
    def _drive_cable(self, mission):
        s = self.state
        with s.lock:
            speed = math.hypot(s.vx_b, s.vy_b) if s.fresh("odom", self.sensor_stale_s) else 0.0
            estop = bool(s.teensy_estop or s.soft_estop)
            fresh = s.fresh("cable", self.sensor_stale_s)
            left = _finite(s.cable)
        if self.cable.reserve_reached(mission.active, fresh, left):
            mission.stop("cable reserve reached (%.1f m left)" % left)
        publish, on = self.cable.update(mission.active, speed, estop, fresh, left)
        if publish:
            self.pub_cable.publish(self._msg["Bool"](data=on))
            if self._cable_logged != on:
                self._cable_logged = on
                log.info("cable dispensing %s", "ON" if on else "OFF")

    def close(self):
        """Stop the ROS thread, then ROS.  The thread must be gone before Python exits, or it aborts."""
        if self._closed:
            return
        self._closed = True
        rclpy = self._rclpy
        try:
            self._executor.shutdown(timeout_sec=2.0)
            self._thread.join(2.0)
            self.node.destroy_node()
        except Exception:  # shutting down twice is harmless
            pass
        try:
            rclpy.try_shutdown()
            # Ctrl-C already shut the context down, which leaves rclpy's signal handler installed.
            from rclpy.signals import uninstall_signal_handlers
            uninstall_signal_handlers()
        except Exception:
            pass


# --------------------------------------------------------------------------------------
# The object circebot_comm.py drives (same interface as RobotSim)
# --------------------------------------------------------------------------------------
class RosRobot:
    def __init__(self, io, state, stale_s=1.0, sensor_stale_s=3.0, battery_low=20.0,
                 gps_enabled_default=False, link_timeout_s=2.0):
        self.io, self.state, self.stale_s = io, state, stale_s
        self.sensor_stale_s, self.battery_low = sensor_stale_s, battery_low
        self.gps_enabled_default, self.link_timeout_s = gps_enabled_default, link_timeout_s
        self._cable_cmd_warned = False

    # ---- command handling (protobuf -> ROS) ---------------------------------
    def handle_command(self, msg):
        """
        Carry out one command.  A message with no command is a heartbeat or an ack: nothing to do.

        Waypoints are only LOADED; the rover waits (READY) until `start`.  Whether each load, start
        or stop was accepted goes back in telemetry.last_command.
        """
        which = msg.WhichOneof("command")
        if which is None:
            return
        seq = int(msg.sequence_number)

        def report(ok, why="", name=which):
            self.state.set_value("last_command", (seq, name, bool(ok), why or ""))
            if not ok:
                log.warning("%s refused: %s", name, why)

        if which == "next_position":
            self.io.load_next(msg.next_position, report)
        elif which == "planned_path":
            self.io.load_path(msg.planned_path, report)
        elif which == "start":
            self.io.start(int(msg.start.path_id), report)
        elif which == "stop":
            self.io.publish_stop(msg.stop.reason, report)
        elif which == "gps_position":
            self.io.publish_gps_reference(msg.gps_position)
        elif which == "cable_dispense":
            if not self._cable_cmd_warned:
                self._cable_cmd_warned = True
                log.warning("cable_dispense from CirceSoft is ignored: CirceBot lays cable by itself")

    def link_alive(self):
        """Mark the link alive (optional hook: circebot_comm.py calls it for every message)."""
        self.state.set_value("heard", True)

    def update(self, dt):
        """Sim stepped physics here. On the real robot ROS callbacks already updated the state."""

    def close(self):
        """Close ROS (optional hook: circebot_comm.py calls it on the way out)."""
        close = getattr(self.io, "close", None)
        if close is not None:
            close()

    # ---- values worked out from the state (call with state.lock held) ----------
    def _battery(self):
        s = self.state
        return pick_battery((percent, volts, present, s.fresh("battery_%d" % i, self.sensor_stale_s))
                            for i, (percent, volts, present) in s.packs.items())

    def _estop(self):
        return bool(self.state.teensy_estop or self.state.soft_estop)

    def _cable_status(self):
        s = self.state
        return cable_status(s.cable, s.fresh("cable", self.sensor_stale_s), s.cable_cmd, self._estop())

    def _gps(self):
        """(GPS switched on for this run, valid fix)."""
        s = self.state
        enabled = self.gps_enabled_default if s.gps_enabled is None else bool(s.gps_enabled)
        return enabled, bool(enabled and s.gps_fix and s.fresh("fix", self.sensor_stale_s))

    def _errors(self):
        """Active CIRCE errors, worst first.  GPS codes are left out when the GPS switch is off."""
        gps_enabled, _ = self._gps()
        return [e for e in self.state.errors if gps_enabled or e.code >> 4 != GPS_SUBSYSTEM]

    # ---- errors ---------------------------------------------------------------
    def error(self):
        with self.state.lock:
            return self._error()

    def _error(self):
        """Pick the ONE problem error_code / error_message show.  Warnings never show here."""
        s = self.state
        # 1. what this bridge sees itself
        pose_age = s.age("pose")
        if pose_age is None:
            return up.ERROR_UNKNOWN, "Waiting for the robot position (no map -> base_link transform)"
        if pose_age > self.stale_s:
            return up.ERROR_UNKNOWN, "No robot position for %.1f s" % pose_age
        silence = s.age("heard")
        if silence is not None and silence > self.link_timeout_s:
            return up.ERROR_COMMUNICATION_FAILURE, "Nothing received from CirceSoft for %.1f s" % silence
        if s.nav.status == navigation.FAILED:
            return up.ERROR_NAVIGATION_FAILED, s.nav.failure_reason or "Navigation failed"
        # 2. the worst ERROR the robot's health monitor reports
        worst = next((e for e in self._errors() if e.severity >= 2), None)
        if worst is not None:
            text = "[0x%02X] %s" % (worst.code, worst.name)
            return legacy_error_for(worst.code), (text + ": " + worst.message) if worst.message else text
        # 3. plain readings the health monitor may not be watching
        if self._cable_status() == up.CABLE_DISPENSE_FAULT:
            return up.ERROR_CABLE_DISPENSER, "Cable dispenser fault (e-stop or no cable left)"
        percent, _, valid = self._battery()
        if valid and percent < self.battery_low:
            return up.ERROR_LOW_BATTERY, "Battery below %.0f%%" % self.battery_low
        gps_enabled, gps_fix = self._gps()
        if gps_enabled and not gps_fix:
            return up.ERROR_GPS_UNAVAILABLE, "No valid GPS fix"
        return up.ERROR_NONE, ""

    # ---- telemetry (ROS -> protobuf) -------------------------------------------
    def fill_telemetry(self, m):
        s = self.state
        with s.lock:
            code, text = self._error()
            m.current_position.x_m, m.current_position.y_m, m.current_position.z_m = (
                _finite(s.x), _finite(s.y), _finite(s.z))
            if s.fresh("odom", self.sensor_stale_s):
                vx, vy, vz = body_to_world(s.vx_b, s.vy_b, s.vz_b, s.yaw)
            else:
                vx = vy = vz = 0.0  # the EKF stopped: do not keep reporting the last speed
            m.current_velocity.vx_mps, m.current_velocity.vy_mps, m.current_velocity.vz_mps = vx, vy, vz
            m.heading_deg = s.heading

            cable_fresh = s.fresh("cable", self.sensor_stale_s)
            m.cable_remaining_m = max(0.0, _finite(s.cable)) if cable_fresh else 0.0
            m.cable_valid = cable_fresh
            m.battery_percent, m.battery_voltage_v, m.battery_valid = self._battery()
            m.estop_active = self._estop()

            m.gps_status.gps_enabled, m.gps_status.gps_fix_valid = self._gps()
            m.gps_status.latitude_deg, m.gps_status.longitude_deg, m.gps_status.altitude_m = s.lat, s.lon, s.alt
            m.gps_status.gps_ever_fixed = s.gps_ever
            fix_age = s.age("fix_good")
            m.gps_status.gps_fix_age_s = 0.0 if (fix_age is None or self._gps()[1]) else fix_age

            n = s.nav
            m.navigation_status = n.status
            m.cable_dispense_status = self._cable_status()
            m.active_path_id = n.path_id
            m.current_waypoint_id = n.reached_id
            p = m.nav_progress
            p.distance_remaining_m, p.eta_s = _finite(n.distance_remaining_m), _finite(n.eta_s)
            p.recoveries, p.navigation_time_s = max(0, n.recoveries), _finite(n.navigation_time_s)
            p.target_waypoint_id, p.waypoints_remaining = n.target_id, n.waypoints_remaining
            p.failure_reason = n.failure_reason
            m.loaded_path_id, m.loaded_waypoint_count = n.loaded_path_id, n.loaded_count
            if s.last_command is not None:
                c = m.last_command
                c.command_sequence, c.command, c.accepted, c.reason = s.last_command

            errors = self._errors()
            m.circe_error_code = errors[0].code if errors else 0
            for e in errors:
                item = m.active_errors.add()
                item.code, item.name, item.severity, item.source, item.message = (
                    e.code, e.name, e.severity, e.source, e.message)
            fresh_level = s.diag_level is not None and s.fresh("diag_level", 5.0)
            m.diagnostics_level = s.diag_level if fresh_level else up.DIAG_STALE
        m.error_code = code
        m.error_message = text

    def summary(self):
        s = self.state
        with s.lock:
            code, text = self._error()
            x, y, n = s.x, s.y, s.nav
            percent, _, valid = self._battery()
            cable = "%.1fm" % s.cable if s.fresh("cable", self.sensor_stale_s) else "--"
            n_errors = len(self._errors())
        nav = up.NavigationStatus.Name(n.status) if n.status in up.NavigationStatus.values() else n.status
        return "pos=(%.2f,%.2f) nav=%s wp=%d batt=%s cable=%s errors=%d err=%s%s" % (
            x, y, nav.replace("NAVIGATION_", ""), n.reached_id, "%.1f%%" % percent if valid else "--", cable,
            n_errors, up.RobotErrorCode.Name(code), " '%s'" % text if text else "")


# ---- hooks used by circebot_comm.py -------------------------------------------------
def add_arguments(ap):
    ap.add_argument("--frame-id", default="map",
                    help="frame the waypoints and the reported position are in (SLAM's map)")
    ap.add_argument("--fallback-frame", default="odom",
                    help="frame to report the position in until --frame-id first appears ('' = none)")
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--stale", type=float, default=1.0, help="seconds without a robot position before reporting an error")
    ap.add_argument("--sensor-stale", type=float, default=3.0,
                    help="seconds before a battery / cable / GPS reading counts as 'not valid'")
    ap.add_argument("--battery-low", type=float, default=20.0, help="percent")
    ap.add_argument("--gps-on", action="store_true",
                    help="treat GPS as switched on until the gps_enabled topic says otherwise")
    ap.add_argument("--cable-reserve", type=float, default=1.0,
                    help="metres of cable never dispensed; a mission that reaches it is stopped")
    ap.add_argument("--leg-max", type=float, default=10.0,
                    help="metres; a waypoint further away is driven as several Nav2 goals "
                         "(leg + handoff must stay under the 15 m costmap half-width)")
    ap.add_argument("--handoff", type=float, default=3.0,
                    help="metres before the end of a leg at which the next one is sent (0 = full stop)")
    ap.add_argument("--link-timeout", type=float, default=2.0,
                    help="seconds without anything from CirceSoft before reporting an error")
    ap.add_argument("--on-link-loss", choices=["continue", "cancel"], default="continue",
                    help="what a running mission does when CirceSoft goes quiet")
    ap.add_argument("--topic", action="append", default=[], metavar="KEY=/topic",
                    help="override a topic, e.g. --topic odom=/robot/odometry (keys: %s)" % ", ".join(TOPICS))


def create(args):
    topics = dict(TOPICS)
    for item in args.topic:
        key, _, name = item.partition("=")
        if key not in topics or not name:
            raise SystemExit("bad --topic %r (keys: %s)" % (item, ", ".join(TOPICS)))
        topics[key] = name
    state = RobotState()
    io = RosIO(state, topics, args.frame_id, fallback_frame=args.fallback_frame, base_frame=args.base_frame,
               stale_s=args.stale, leg_max=args.leg_max, handoff=args.handoff,
               link_timeout_s=args.link_timeout, on_link_loss=args.on_link_loss,
               sensor_stale_s=args.sensor_stale, cable_reserve_m=args.cable_reserve)
    return RosRobot(io, state, args.stale, sensor_stale_s=args.sensor_stale, battery_low=args.battery_low,
                    gps_enabled_default=args.gps_on, link_timeout_s=args.link_timeout)
