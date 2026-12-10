#!/usr/bin/env python3
"""Runtime health checks for CIRCE, published on /diagnostics.

Watches USB devices, sensors by their output rate (raw subscriptions, no deserialising),
SLAM, the EKF and TF, Nav2, the Teensy, the batteries (through the Teensy's BMS link) and
the host (temperature, power, CPU, memory, disk). Rates use the node clock, so use_sim_time
works. Labels start with their analyzer group word (Lidar, Camera, IMU, Motor, EKF, SLAM,
Navigation, Teensy, Battery, Host) and contain no '/'.

Every status carries a circe_error_codes code, and the code's severity sets its level.
"""

import math
import os
import shutil
import subprocess
import time
from collections import deque
from pathlib import Path

import psutil
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from circe_error_codes import Code, hex_str, INFO, RunLog
from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import DiagnosticTask, Updater
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import BatteryState, Range
from std_msgs.msg import Bool, Float32, UInt8
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

OK = DiagnosticStatus.OK
WARN = DiagnosticStatus.WARN
ERROR = DiagnosticStatus.ERROR
_LEVELS = {'OK': OK, 'WARN': WARN, 'ERROR': ERROR}

# This run's error code file; started by HealthMonitor if error_log_dir is set.
_RUN_LOG = RunLog()

# Permissive QoS so one profile matches every publisher.
_ANY_PUBLISHER = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)

_TF_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)

# /tf_static, action status and the Teensy's on-change topics.
_LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

# vcgencmd get_throttled bits, worst first; << 16 = "since boot".
_THROTTLE_BITS = (
    (0x1, 'under-voltage', Code.HOST_POWER_LOW),
    (0x2, 'ARM frequency capped', Code.HOST_HOT),
    (0x4, 'throttled', Code.HOST_HOT),
    (0x8, 'soft temperature limit', Code.HOST_HOT),
)

# Pi 4 / Pi 5 sysfs paths for the throttle flags.
_THROTTLE_SYSFS = ('/sys/devices/platform/*/*firmware/get_throttled',
                   '/sys/devices/platform/*firmware/get_throttled')

_USB_DEVICES = Path('/sys/bus/usb/devices')

# A reading must move this far to count as changed (ultrasonic noise is ~1 cm).
_ULTRASONIC_CHANGE_M = 0.03
_ULTRASONIC_TIMEOUT_S = 3.0
_TEENSY_DATA_TIMEOUT_S = 3.0

_BATTERY_STATUS = {
    BatteryState.POWER_SUPPLY_STATUS_CHARGING: 'charging',
    BatteryState.POWER_SUPPLY_STATUS_DISCHARGING: 'discharging',
    BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING: 'idle',
    BatteryState.POWER_SUPPLY_STATUS_FULL: 'full',
}
_BATTERY_HEALTH = {
    BatteryState.POWER_SUPPLY_HEALTH_GOOD: 'good',
    BatteryState.POWER_SUPPLY_HEALTH_OVERHEAT: 'overheat',
    BatteryState.POWER_SUPPLY_HEALTH_DEAD: 'undervoltage',
    BatteryState.POWER_SUPPLY_HEALTH_OVERVOLTAGE: 'overvoltage',
    BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE: 'BMS alarm',
    BatteryState.POWER_SUPPLY_HEALTH_COLD: 'too cold',
}


def _threshold(value, warn, error, warn_code, error_code):
    if value >= error:
        return error_code
    if value >= warn:
        return warn_code
    return Code.NONE


def _report(stat, code, message):
    """Set the summary from a code: its severity is the level; NONE shows no number."""
    info = INFO[code]
    stat.summary(_LEVELS[info.severity], f'[{hex_str(code)}] {message}' if code else message)
    stat.add('Error code', hex_str(code))
    stat.add('Error name', info.name)
    _RUN_LOG.record(stat.name, code, message)


def _rate_codes(prefix):
    """(stable, low, no data) codes for a check.

    PREFIX_STABLE is optional. A prefix with only one of RATE_LOW and NO_DATA uses it for
    both. KeyError if it has neither.
    """
    members = Code.__members__
    low = members.get(f'{prefix}_RATE_LOW')
    no_data = members.get(f'{prefix}_NO_DATA')
    if low is None and no_data is None:
        raise KeyError(f'{prefix}_RATE_LOW')
    return members.get(f'{prefix}_STABLE', Code.NONE), low or no_data, no_data or low


def _fixed(code, message):
    """Task that always reports the same status (puts config errors in the tree)."""
    def run(stat):
        _report(stat, code, message)
        return stat
    return run


def _usb_vendor_present(vendor):
    for path in _USB_DEVICES.glob('*/idVendor'):
        try:
            if path.read_text().strip() == vendor:
                return True
        except OSError:
            continue
    return False


def _connection(source, is_connected, connected, disconnected):
    """Task reporting whether a USB device is plugged in."""
    def run(stat):
        stat.add('Source', source)
        if is_connected():
            _report(stat, connected, f'{source} found')
        else:
            _report(stat, disconnected, f'{source} not found')
        return stat
    return run


def _over_current_counts():
    """Port -> how many times the kernel has seen it draw too much current."""
    counts = {}
    for path in _USB_DEVICES.glob('*/*-port*/over_current_count'):
        try:
            counts[path.parent.name] = int(path.read_text())
        except (OSError, ValueError):
            continue
    return counts


def _nav2_error_names():
    """Nav2 result error number -> name, e.g. 'planner GOAL_OUTSIDE_MAP'."""
    names = {}
    for action, server in ((ComputePathToPose, 'planner'), (FollowPath, 'controller')):
        # Message constants are properties of the generated metaclass.
        for name in dir(type(action.Result)):
            if name.isupper() and not name.startswith('_') and name != 'NONE':
                names[getattr(action.Result, name)] = f'{server} {name}'
    return names


class _Latest:
    """Last value on a topic; fresh() is False once it is older than timeout_s."""

    def __init__(self, node, msg_type, topic, qos, timeout_s=0.0, read=lambda msg: msg.data):
        self.value = None
        self._clock = node.get_clock()
        self._timeout_ns = int(timeout_s * 1e9)
        self._read = read
        self._at = None
        node.create_subscription(msg_type, topic, self._on_msg, qos)

    def _on_msg(self, msg):
        self.value = self._read(msg)
        self._at = self._clock.now().nanoseconds

    def fresh(self):
        return (self._at is not None
                and self._clock.now().nanoseconds - self._at < self._timeout_ns)


class _Rate(DiagnosticTask):
    """Message rate over the last `window` update periods, timed on the node's clock
    (FrequencyStatus uses wall time even with use_sim_time)."""

    def __init__(self, label, source, codes, min_hz, window, clock):
        super().__init__(label)
        self.source = source
        self.stable, self.rate_low, self.no_data = codes
        self.min_hz = min_hz
        self._clock = clock
        self._count = 0
        self._history = deque(maxlen=max(int(window), 1) + 1)

    def tick(self):
        self._count += 1

    def run(self, stat):
        now = self._clock.now()
        if self._history and now < self._history[-1][0]:
            # Clock jumped back (sim reset): start a new window.
            self._history.clear()
        if now.nanoseconds > 0:
            self._history.append((now, self._count))

        stat.add('Source', self.source)
        stat.add('Events since startup', str(self._count))
        if len(self._history) < 2:
            if self._count:
                _report(stat, Code.NONE, 'receiving, measuring rate')
            else:
                _report(stat, self.no_data, f'no messages on {self.source}')
            return stat

        start, start_count = self._history[0]
        window = (now - start).nanoseconds * 1e-9
        events = self._count - start_count
        hz = events / window

        if events == 0:
            _report(stat, self.no_data, f'no messages on {self.source}')
        elif hz < self.min_hz:
            _report(stat, self.rate_low, f'{hz:.1f} Hz, below {self.min_hz:g}')
        else:
            _report(stat, self.stable, f'{hz:.1f} Hz')
        stat.add('Actual frequency (Hz)', f'{hz:.3f}')
        stat.add('Minimum acceptable frequency (Hz)', f'{self.min_hz:g}')
        stat.add('Events in window', str(events))
        stat.add('Duration of window (s)', f'{window:.3f}')
        return stat


class _SampledRate(DiagnosticTask):
    """Message rate from short bursts, for topics too fast to count continuously.

    Each rclpy callback costs ~0.6 ms on the Pi, so counting 200 Hz IMU nonstop took a
    large share of a core. Instead: subscribe for `on_s` seconds every `period_s`, rate the
    burst from first to last arrival (so the subscription's matching delay doesn't read as
    a low rate), then unsubscribe. A dead topic is reported within one period.

    With `active` set, sampling only runs while active() is true.
    """

    def __init__(self, label, source, codes, min_hz, node, subscribe, on_s, period_s,
                 active=None):
        super().__init__(label)
        self.source = source
        self.stable, self.rate_low, self.no_data = codes
        self.min_hz = min_hz
        self._node = node
        self._subscribe = subscribe     # subscribe(callback) -> Subscription
        self._active = active
        self._on_ns = int(on_s * 1e9)
        # How long a burst waits for its first message before calling the topic dead.
        self._grace_ns = int(2.0 * 1e9)
        self.on_s = on_s
        self.period_s = period_s
        self._sub = None
        self._poll = None
        self._total = 0
        self._result = None             # (events, first_ns, last_ns) of the last burst
        node.create_timer(period_s, self._open)
        self._open()

    def tick(self):
        now = self._node.get_clock().now().nanoseconds
        if self._n == 0:
            self._first = now
        self._last = now
        self._n += 1

    def _open(self):
        if self._sub is not None:
            return
        if self._active is not None and not self._active():
            self._result = None
            return
        self._n = 0
        self._first = self._last = None
        self._opened = self._node.get_clock().now().nanoseconds
        self._sub = self._subscribe(self.tick)
        self._poll = self._node.create_timer(0.25, self._maybe_close)

    def _maybe_close(self):
        now = self._node.get_clock().now().nanoseconds
        full = self._n > 0 and now - self._first >= self._on_ns
        if not full and now - self._opened < self._on_ns + self._grace_ns:
            return
        self._node.destroy_timer(self._poll)
        self._node.destroy_subscription(self._sub)
        self._poll = self._sub = None
        self._total += self._n
        self._result = (self._n, self._first, self._last)

    def run(self, stat):
        stat.add('Source', self.source)
        stat.add('Sampling', f'{self.on_s:g} s every {self.period_s:g} s')
        stat.add('Events since startup', str(self._total))
        if self._active is not None and not self._active():
            _report(stat, Code.NONE, 'no goal running')
            return stat
        if self._result is None:
            _report(stat, Code.NONE, 'measuring rate')
            return stat

        events, first, last = self._result
        if events == 0:
            _report(stat, self.no_data, f'no messages on {self.source}')
            return stat
        span = (last - first) * 1e-9
        hz = (events - 1) / span if events > 1 and span > 0.0 else events / self.on_s

        if hz < self.min_hz:
            _report(stat, self.rate_low, f'{hz:.1f} Hz, below {self.min_hz:g}')
        else:
            _report(stat, self.stable, f'{hz:.1f} Hz')
        stat.add('Actual frequency (Hz)', f'{hz:.3f}')
        stat.add('Minimum acceptable frequency (Hz)', f'{self.min_hz:g}')
        stat.add('Events in last sample', str(events))
        return stat


class _StaticFrames(DiagnosticTask):
    """Sensor frames that /tf_static does not connect to the base frame."""

    def __init__(self, label, node, base, frames):
        super().__init__(label)
        self._base = base
        self._frames = frames
        self._parents = {}
        node.create_subscription(TFMessage, '/tf_static', self._on_static, _LATCHED)

    def _on_static(self, msg):
        for tf in msg.transforms:
            self._parents[tf.child_frame_id.lstrip('/')] = tf.header.frame_id.lstrip('/')

    def _connected(self, frame):
        seen = set()
        while frame != self._base:
            if frame in seen or frame not in self._parents:
                return False
            seen.add(frame)
            frame = self._parents[frame]
        return True

    def run(self, stat):
        missing = [f for f in self._frames if not self._connected(f)]
        if missing:
            _report(stat, Code.TF_SENSOR_MISSING,
                    f'no transform from {self._base} to {", ".join(missing)}')
        else:
            _report(stat, Code.NONE, f'{len(self._frames)} sensor frames connected')
        return stat


class _Nav2Servers(DiagnosticTask):
    """Every Nav2 server is running and the lifecycle manager says the stack is active."""

    # An is_active request unanswered this long is asked again. A reply can be lost (a
    # request sent the moment the service appears, or a heavily loaded machine); waiting
    # for it forever left NAV2_STOPPED up for a whole run while Nav2 was working.
    CALL_TIMEOUT_S = 3.0

    def __init__(self, label, node, manager, servers):
        super().__init__(label)
        self._node = node
        self._servers = servers
        self._client = node.create_client(Trigger, f'/{manager}/is_active')
        self._call = None
        self._call_sent = 0.0
        self._active = False

    def _drop_call(self):
        if self._call is not None and not self._call.done():
            self._client.remove_pending_request(self._call)
            self._call.cancel()
        self._call = None

    def _poll(self):
        if not self._client.service_is_ready():
            self._drop_call()
            self._active = False
            return
        if self._call is not None and not self._call.done():
            if time.monotonic() - self._call_sent < self.CALL_TIMEOUT_S:
                return                      # still waiting; keep the last answer
            self._drop_call()               # no reply: ask again
        elif self._call is not None:
            result = self._call.result()
            self._active = result is not None and result.success
        self._call = self._client.call_async(Trigger.Request())
        self._call_sent = time.monotonic()

    def run(self, stat):
        self._poll()
        missing = sorted(set(self._servers) - set(self._node.get_node_names()))
        if missing:
            _report(stat, Code.NAV2_STOPPED, f'not running: {", ".join(missing)}')
        elif not self._active:
            _report(stat, Code.NAV2_STOPPED, 'servers are not active')
        else:
            _report(stat, Code.NONE, f'{len(self._servers)} servers active')
        return stat


class _Nav2Goal(DiagnosticTask):
    """Whether a goal is running; an abort and its reason stay up until the next goal."""

    def __init__(self, label, node, action):
        super().__init__(label)
        self.running = False
        self._reason = None
        self._handled = set()
        self._error_names = _nav2_error_names()
        self._client = node.create_client(NavigateToPose.Impl.GetResultService,
                                          f'{action}/_action/get_result')
        node.create_subscription(GoalStatusArray, f'{action}/_action/status',
                                 self._on_status, _LATCHED)

    def is_running(self):
        return self.running

    def _on_status(self, msg):
        self.running = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                        GoalStatus.STATUS_CANCELING)
                           for s in msg.status_list)
        if self.running:
            self._reason = None
            # A goal that shows up aborted while another one runs was replaced by it
            # (Nav2 aborts the goal a new one preempts). That is how cable_mission hands
            # over between legs, not a failure: never report it later.
            self._handled.update(
                bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                if s.status == GoalStatus.STATUS_ABORTED)
            return
        for status in msg.status_list:
            uuid = bytes(status.goal_info.goal_id.uuid)
            if status.status == GoalStatus.STATUS_ABORTED and uuid not in self._handled:
                self._handled.add(uuid)
                self._fetch_reason(status.goal_info.goal_id)

    def _fetch_reason(self, goal_id):
        if not self._client.service_is_ready():
            self._reason = 'no reason available'
            return
        request = NavigateToPose.Impl.GetResultService.Request(goal_id=goal_id)
        self._client.call_async(request).add_done_callback(self._on_result)

    def _on_result(self, future):
        response = future.result()
        result = response.result if response is not None else None
        if result is None:
            self._reason = 'no reason available'
        elif result.error_msg:
            self._reason = result.error_msg
        elif result.error_code:
            self._reason = self._error_names.get(result.error_code,
                                                 f'Nav2 error code {result.error_code}')
        else:
            self._reason = 'no reason given'

    def run(self, stat):
        if self._reason is not None:
            _report(stat, Code.NAV2_GOAL_ABORTED, f'goal aborted: {self._reason}')
        else:
            _report(stat, Code.NONE, 'goal running' if self.running else 'no goal running')
        return stat


class _Travel:
    """Distance driven, summed from odometry in steps too big to be EKF jitter."""

    STEP_M = 0.05

    def __init__(self, node, topic):
        self.distance = 0.0
        self._anchor = None
        node.create_subscription(Odometry, topic, self._on_odom, 10)

    def _on_odom(self, msg):
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self._anchor is None:
            self._anchor = here
            return
        moved = math.dist(here, self._anchor)
        if moved >= self.STEP_M:
            self.distance += moved
            self._anchor = here


class _Ultrasonic(DiagnosticTask):
    """Silent sensor, or a reading that stays frozen while the rover drives."""

    def __init__(self, label, node, topic, travel, stuck_after_m):
        super().__init__(label)
        self.topic = topic
        self._clock = node.get_clock()
        self._travel = travel
        self._stuck_after_m = stuck_after_m
        self._range = None
        self._at = None
        self._reference = None          # (range, distance driven) at the last change
        node.create_subscription(Range, topic, self._on_range, 10)

    def _on_range(self, msg):
        self._at = self._clock.now().nanoseconds
        self._range = msg.range
        if not math.isfinite(msg.range):
            # Out of range or silent: nothing to compare with the rover's movement.
            self._reference = None
        elif (self._reference is None
              or abs(msg.range - self._reference[0]) > _ULTRASONIC_CHANGE_M):
            self._reference = (msg.range, self._travel.distance)

    def run(self, stat):
        stat.add('Source', self.topic)
        age = None if self._at is None else (self._clock.now().nanoseconds - self._at) * 1e-9
        if age is None or age >= _ULTRASONIC_TIMEOUT_S:
            _report(stat, Code.ULTRASONIC_NO_DATA, f'no messages on {self.topic}')
            return stat
        if math.isnan(self._range):
            _report(stat, Code.ULTRASONIC_NO_DATA, 'sensor is silent')
            return stat
        if not math.isfinite(self._range):
            _report(stat, Code.NONE, 'out of range')
            return stat
        moved = self._travel.distance - self._reference[1]
        if moved >= self._stuck_after_m:
            _report(stat, Code.ULTRASONIC_BAD_READINGS,
                    f'{self._range:.2f} m unchanged over {moved:.1f} m of driving')
        else:
            _report(stat, Code.NONE, f'{self._range:.2f} m')
        return stat


class HealthMonitor(Node):

    def __init__(self):
        super().__init__('circe_health_monitor')
        self._updater = Updater(self)
        self._updater.setHardwareID('circe')

        log_dir = self.declare_parameter('error_log_dir', '').value
        if log_dir:
            try:
                _RUN_LOG.start(log_dir)
                self.get_logger().info(f'error code log: {_RUN_LOG.path}')
            except OSError as exc:
                self.get_logger().warn(f'not logging error codes to {log_dir}: {exc}')

        window = self.declare_parameter('window_size', 5).value
        # Checks with sample_s > 0 subscribe in bursts on this period (_SampledRate).
        self._sample_period = self._num('sample_period', 5.0)
        self._goal_running = lambda: False
        self._add_nav2_checks()
        self._add_connection_checks()
        self._add_rate_checks(window)
        self._add_tf_checks(window)
        self._add_teensy_checks()
        self._add_host_checks()

        if not self._updater.tasks:
            self.get_logger().warn('every check is disabled; publishing nothing useful')

    def _num(self, name, default):
        """Numeric parameter that accepts int or float."""
        return float(self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True)).value)

    def _nums(self, name, default):
        """List of numbers (a bare number becomes a one-element list)."""
        value = self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True)).value
        if isinstance(value, (int, float)):
            return [float(value)]
        return [float(v) for v in value]

    def _misconfigured(self, label, problem):
        self.get_logger().error(f'{label}: {problem}')
        self._updater.add(label, _fixed(Code.CHECK_MISCONFIGURED, problem))


    def _add_nav2_checks(self):
        if not self.declare_parameter('nav2.enabled', True).value:
            self.get_logger().info('Navigation: disabled')
            return
        manager = self.declare_parameter(
            'nav2.manager', 'lifecycle_manager_navigation').value
        servers = list(self.declare_parameter('nav2.servers', ['bt_navigator']).value)
        action = self.declare_parameter('nav2.goal_action', '/navigate_to_pose').value

        self._updater.add(_Nav2Servers('Navigation servers', self, manager, servers))
        goal = _Nav2Goal('Navigation goal', self, action)
        self._goal_running = goal.is_running
        self._updater.add(goal)


    def _add_connection_checks(self):
        names = self.declare_parameter(
            'connection_checks', Parameter.Type.STRING_ARRAY).value
        for name in names or []:
            label = self.declare_parameter(f'{name}.label', name).value
            enabled = self.declare_parameter(f'{name}.enabled', True).value
            device = self.declare_parameter(f'{name}.device', '').value
            vendor = self.declare_parameter(f'{name}.usb_vendor', '').value
            connected = self.declare_parameter(f'{name}.connected_code', '').value
            disconnected = self.declare_parameter(f'{name}.disconnected_code', '').value

            if not enabled:
                self.get_logger().info(f'{label}: disabled')
                continue
            if bool(device) == bool(vendor):
                self._misconfigured(
                    label, f'misconfigured: {name} needs one of device and usb_vendor')
                continue
            try:
                codes = Code[connected], Code[disconnected]
            except KeyError as exc:
                self._misconfigured(
                    label, f'misconfigured: {name} names code {exc}, not in circe_error_codes')
                continue

            if device:
                task = _connection(device, Path(device).exists, *codes)
            else:
                task = _connection(f'USB vendor {vendor}',
                                   lambda v=vendor: _usb_vendor_present(v), *codes)
            self._updater.add(label, task)


    def _add_rate_checks(self, window):
        names = self.declare_parameter('rate_checks', Parameter.Type.STRING_ARRAY).value
        for name in names or []:
            label = self.declare_parameter(f'{name}.label', name).value
            enabled = self.declare_parameter(f'{name}.enabled', True).value
            topic = self.declare_parameter(f'{name}.topic', '').value
            type_name = self.declare_parameter(f'{name}.type', '').value
            prefix = self.declare_parameter(f'{name}.code_prefix', '').value
            min_hz = self._num(f'{name}.min_hz', 1.0)
            sample_s = self._num(f'{name}.sample_s', 0.0)
            check_window = self.declare_parameter(f'{name}.window_size', window).value
            # Needs sample_s > 0.
            while_goal = self.declare_parameter(f'{name}.while_goal', False).value

            if not enabled:
                self.get_logger().info(f'{label}: disabled')
                continue

            try:
                msg_type = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError):
                self._misconfigured(
                    label, (f'misconfigured: {name}.type "{type_name}" is not a message '
                            'type (expected e.g. sensor_msgs/msg/LaserScan)'))
                continue
            if not topic:
                self._misconfigured(label, f'misconfigured: {name}.topic is not set')
                continue
            try:
                codes = _rate_codes(prefix)
            except KeyError as exc:
                self._misconfigured(
                    label, (f'misconfigured: {name}.code_prefix "{prefix}" needs code '
                            f'{exc} in circe_error_codes'))
                continue

            if sample_s > 0.0:
                def subscribe(tick, msg_type=msg_type, topic=topic):
                    return self.create_subscription(
                        msg_type, topic, lambda _raw: tick(), _ANY_PUBLISHER, raw=True)
                check = _SampledRate(label, topic, codes, min_hz, self, subscribe,
                                     sample_s, self._sample_period,
                                     self._goal_running if while_goal else None)
            else:
                check = _Rate(label, topic, codes, min_hz, check_window, self.get_clock())
                self.create_subscription(msg_type, topic, lambda _raw, c=check: c.tick(),
                                         _ANY_PUBLISHER, raw=True)
            self._updater.add(check)


    def _add_tf_checks(self, window):
        self._add_tf_check('slam', 'SLAM', 'map', 'odom', 20.0, window,
                           (Code.NONE, Code.TF_MAP_ODOM_RATE_LOW, Code.TF_MAP_ODOM_MISSING))
        self._add_tf_check('odom_tf', 'EKF', 'odom', 'base_link', 0.0, window,
                           (Code.NONE, Code.TF_ODOM_BASE_MISSING, Code.TF_ODOM_BASE_MISSING))

        base = self.declare_parameter('tf_sensors.base_frame', 'base_link').value
        frames = list(self.declare_parameter('tf_sensors.frames', ['lidar_link']).value)
        if self.declare_parameter('tf_sensors.enabled', True).value:
            self._updater.add(_StaticFrames('EKF sensor transforms', self, base, frames))
        # E-stop: the button cuts the motor controller, odom_watchdog sees /odometry/wheels
        # stop and latches /odom_watchdog/estop. The Teensy e-stop input was removed 2026-12-03.
        estop_topic = self.declare_parameter('estop_topic', '/odom_watchdog/estop').value
        self._estop = _Latest(self, Bool, estop_topic, _LATCHED)
        self._updater.add('EKF e-stop', self._estop_check)

    def _add_tf_check(self, name, group, parent, child, min_hz, window, codes):
        """Count parent -> child broadcasts on /tf."""
        enabled = self.declare_parameter(f'{name}.enabled', True).value
        parent = self.declare_parameter(f'{name}.parent_frame', parent).value
        child = self.declare_parameter(f'{name}.child_frame', child).value
        min_hz = self._num(f'{name}.min_hz', min_hz)
        # /tf carries every transform (~95 Hz), all decoded here, so it is sampled.
        sample_s = self._num(f'{name}.sample_s', 1.0)
        label = f'{group} {parent} to {child}'
        if not enabled:
            self.get_logger().info(f'{label}: disabled')
            return

        source = f'{parent} -> {child} on /tf'

        def subscribe(tick):
            def on_tf(msg):
                for tf in msg.transforms:
                    if (tf.child_frame_id.lstrip('/') == child
                            and tf.header.frame_id.lstrip('/') == parent):
                        tick()
            return self.create_subscription(TFMessage, '/tf', on_tf, _TF_QOS)

        if sample_s > 0.0:
            check = _SampledRate(label, source, codes, min_hz, self, subscribe,
                                 sample_s, self._sample_period)
        else:
            check = _Rate(label, source, codes, min_hz, window, self.get_clock())
            subscribe(check.tick)
        self._updater.add(check)


    def _add_teensy_checks(self):
        if not self.declare_parameter('teensy.enabled', False).value:
            self.get_logger().info('Teensy: disabled')
            return

        self._cable_low = self._num('teensy.cable_low_m', 5.0)
        self._battery_low = self._num('teensy.battery_low_percent', 20.0)
        self._gps_min_sats = self._num('teensy.gps_min_satellites', 4)
        stuck_after = self._num('teensy.ultrasonic_stuck_after_m', 1.0)
        battery_topics = list(self.declare_parameter(
            'teensy.battery_topics', ['/battery/bms_0', '/battery/bms_1']).value)
        # One name per battery topic: the item's label under Battery in rqt_robot_monitor.
        battery_names = list(self.declare_parameter(
            'teensy.battery_names', ['Electronics', 'Motor controller']).value)
        self._battery_cells = int(self._num('teensy.battery_cells', 4))
        ultrasonic_topics = list(self.declare_parameter(
            'teensy.ultrasonic_topics',
            ['/ultrasonic/sensor_0', '/ultrasonic/sensor_1']).value)
        odom_topic = self.declare_parameter('teensy.odom_topic', '/odometry/filtered').value

        self._teensy = _Latest(self, Bool, '/teensy/connected', _LATCHED)
        self._pi_alive = _Latest(self, Bool, '/teensy/pi_alive', _LATCHED)
        self._cable = _Latest(self, Float32, '/spool/cable_remaining', 10,
                              _TEENSY_DATA_TIMEOUT_S)
        self._satellites = _Latest(self, UInt8, '/gps/satellites', 10,
                                   _TEENSY_DATA_TIMEOUT_S)

        self._updater.add('Teensy link', self._teensy_link)
        self._updater.add('Teensy watchdog', self._teensy_watchdog)
        self._updater.add('Teensy cable', self._teensy_cable)
        # Own analyzer group (Battery) in rqt_robot_monitor; the data still comes from the
        # Teensy's BMS link, so these checks live and die with teensy.enabled.
        if len(battery_names) != len(battery_topics) or any('/' in n for n in battery_names):
            self._misconfigured(
                'Battery names',
                'misconfigured: teensy.battery_names needs one name (no "/") per entry in '
                'teensy.battery_topics')
            battery_names = [f'pack {i}' for i in range(len(battery_topics))]
        for name, topic in zip(battery_names, battery_topics):
            reading = _Latest(self, BatteryState, topic, 10, _TEENSY_DATA_TIMEOUT_S,
                              lambda msg: msg)
            self._updater.add(f'Battery {name}',
                              lambda stat, r=reading, t=topic: self._battery(stat, r, t))
            # Its own line under Battery, so the cell voltages show in the rqt_robot_monitor
            # tree without opening the pack's item.
            self._updater.add(f'Battery {name} cells',
                              lambda stat, r=reading, t=topic: self._battery_cell_line(stat, r, t))
        self._updater.add('Teensy GPS', self._teensy_gps)
        travel = _Travel(self, odom_topic)
        for i, topic in enumerate(ultrasonic_topics):
            self._updater.add(_Ultrasonic(f'Teensy ultrasonic {i}', self, topic, travel,
                                          stuck_after))

    def _teensy_link(self, stat):
        if self._teensy.value:
            _report(stat, Code.NONE, 'connected')
        else:
            _report(stat, Code.TEENSY_DISCONNECTED, 'no heartbeat from the Teensy')
        return stat

    def _estop_check(self, stat):
        if self._estop.value:
            _report(stat, Code.ESTOP_PRESSED,
                    'e-stop active (odom_watchdog: wheel odometry stopped); drive and spool stopped')
        else:
            _report(stat, Code.NONE, 'released')
        return stat

    def _teensy_watchdog(self, stat):
        if self._teensy.value and self._pi_alive.value is False:
            _report(stat, Code.WATCHDOG_TRIPPED, 'Teensy stopped hearing the Pi heartbeat')
        else:
            _report(stat, Code.NONE, 'OK')
        return stat

    def _teensy_cable(self, stat):
        if not self._cable.fresh():
            _report(stat, Code.NONE, 'no reading')
            return stat
        metres = self._cable.value
        _report(stat, Code.CABLE_LOW if metres < self._cable_low else Code.NONE,
                f'{metres:.1f} m left')
        stat.add('Warn below (m)', f'{self._cable_low:g}')
        return stat

    def _battery(self, stat, reading, topic):
        """One BMS pack: charge, voltage, current draw, power and every cell voltage."""
        stat.add('Topic', topic)
        msg = reading.value
        if not reading.fresh():
            _report(stat, Code.NONE, f'no reading: nothing on {topic} (bridge running?)')
            return stat
        if not msg.present or math.isnan(msg.percentage):
            _report(stat, Code.NONE, 'no data from this BMS (Teensy reports NO_DATA)')
            return stat

        percent = msg.percentage * 100.0
        # BatteryState current is + while charging; draw is + while the rover uses power.
        draw = -msg.current
        power = msg.voltage * draw
        have_temp = not math.isnan(msg.temperature)
        _report(stat, Code.BATTERY_LOW if percent < self._battery_low else Code.NONE,
                f'{percent:.0f}%, {msg.voltage:.2f} V, {draw:.2f} A, {power:.0f} W'
                + (f', {msg.temperature:.0f} C' if have_temp else ''))
        stat.add('Battery (%)', f'{percent:.0f}')
        stat.add('Voltage (V)', f'{msg.voltage:.2f}')
        stat.add('Current draw (A)', f'{draw:.2f}')
        stat.add('Power output (W)', f'{power:.1f}')
        stat.add('State', _BATTERY_STATUS.get(msg.power_supply_status, 'unknown'))
        stat.add('Health', _BATTERY_HEALTH.get(msg.power_supply_health, 'unknown'))
        # The warmer of the BMS's two battery probes (teensy_bridge), degrees Celsius.
        stat.add('Temperature (C)', f'{msg.temperature:.0f}' if have_temp else 'no reading')
        # Only the pack's own cells: a BMS set up for more strings reports extra entries.
        reported = len(msg.cell_voltage)
        cells = list(msg.cell_voltage)[:self._battery_cells]
        stat.add('Cells', str(self._battery_cells) if reported >= self._battery_cells else
                 f'{reported} reported, expected {self._battery_cells}')
        if cells:
            stat.add('Lowest cell (V)', f'{min(cells):.3f}')
            stat.add('Highest cell (V)', f'{max(cells):.3f}')
            stat.add('Cell spread (mV)', f'{(max(cells) - min(cells)) * 1000.0:.0f}')
        for i, volts in enumerate(cells, start=1):
            stat.add(f'Cell {i} (V)', f'{volts:.3f}')
        stat.add('Warn below (%)', f'{self._battery_low:g}')
        return stat

    def _battery_cell_line(self, stat, reading, topic):
        """One BMS pack's cell voltages on one line, e.g. '4.006 / 3.995 / 3.987 / 4.011 V'."""
        stat.add('Topic', topic)
        msg = reading.value
        if not reading.fresh():
            _report(stat, Code.NONE, f'no reading: nothing on {topic} (bridge running?)')
            return stat
        if not msg.present:
            _report(stat, Code.NONE, 'no data from this BMS (Teensy reports NO_DATA)')
            return stat
        cells = list(msg.cell_voltage)[:self._battery_cells]
        if not cells:
            _report(stat, Code.NONE, 'no cell voltages from this BMS yet')
            return stat
        spread_mv = (max(cells) - min(cells)) * 1000.0
        _report(stat, Code.NONE,
                ' / '.join(f'{v:.3f}' for v in cells) + f' V, spread {spread_mv:.0f} mV')
        for i, volts in enumerate(cells, start=1):
            stat.add(f'Cell {i} (V)', f'{volts:.3f}')
        stat.add('Lowest cell (V)', f'{min(cells):.3f}')
        stat.add('Highest cell (V)', f'{max(cells):.3f}')
        stat.add('Cell spread (mV)', f'{spread_mv:.0f}')
        return stat

    def _teensy_gps(self, stat):
        if not self._satellites.fresh():
            _report(stat, Code.GPS_NO_DATA, 'no values from the GPS')
            return stat
        count = self._satellites.value
        if count < self._gps_min_sats:
            _report(stat, Code.GPS_LOW_SATELLITES,
                    f'{count} satellites, need {self._gps_min_sats:g}')
        else:
            _report(stat, Code.NONE, f'{count} satellites')
        return stat


    def _add_host_checks(self):
        if not self.declare_parameter('host.enabled', True).value:
            self.get_logger().info('Host: disabled')
            return

        zone_types = list(self.declare_parameter(
            'host.thermal_zone_types', ['cpu-thermal', 'x86_pkg_temp']).value)
        temp_warn = self._nums('host.temp_warn_c', [70.0, 90.0])
        temp_error = self._nums('host.temp_error_c', [80.0, 100.0])
        self._cpu_warn = self._num('host.cpu_warn_percent', 90.0)
        self._cpu_recent = deque(maxlen=max(1, int(self._num('host.cpu_window', 5))))
        self._mem_warn = self._num('host.memory_warn_percent', 85.0)
        self._mem_error = self._num('host.memory_error_percent', 95.0)
        self._disk_path = self.declare_parameter('host.disk_path', '/').value
        self._disk_full = self._num('host.disk_full_percent', 95.0)

        self._zones = {}
        for zone in sorted(Path('/sys/class/thermal').glob('thermal_zone*')):
            try:
                self._zones.setdefault((zone / 'type').read_text().strip(), zone / 'temp')
            except OSError:
                continue
        self._temp_zone = next(
            ((t, self._zones[t],
              temp_warn[i if len(temp_warn) > 1 else 0],
              temp_error[i if len(temp_error) > 1 else 0])
             for i, t in enumerate(zone_types) if t in self._zones), None)

        self._throttle_source = self._find_throttle_source()
        self._usb_counts_at_start = _over_current_counts()
        # Prime cpu_percent so the first reading covers one update period, not 0 s.
        psutil.cpu_percent(None, percpu=True)

        if {len(temp_warn), len(temp_error)} - {1, len(zone_types)}:
            self._misconfigured(
                'Host CPU temperature',
                ('misconfigured: host.temp_warn_c and host.temp_error_c need one '
                 'value, or one per entry in host.thermal_zone_types'))
        else:
            self._updater.add('Host CPU temperature', self._host_temperature)
        self._updater.add('Host CPU usage', self._host_cpu)
        self._updater.add('Host power', self._host_power)
        self._updater.add('Host USB power', self._host_usb_power)
        self._updater.add('Host memory', self._host_memory)
        self._updater.add('Host disk', self._host_disk)

    @staticmethod
    def _find_throttle_source():
        for pattern in _THROTTLE_SYSFS:
            for path in sorted(Path('/').glob(pattern.lstrip('/'))):
                return ('sysfs', str(path))
        exe = shutil.which('vcgencmd')
        if exe:
            return ('vcgencmd', exe)
        return None

    def _read_throttled(self):
        kind, where = self._throttle_source
        if kind == 'sysfs':
            return int(Path(where).read_text().strip(), 16)
        out = subprocess.run([where, 'get_throttled'], capture_output=True, text=True,
                             timeout=2.0, check=False)
        if out.returncode != 0 or '=' not in out.stdout:
            # Usually: user not in the `video` group.
            raise OSError((out.stderr or out.stdout).strip() or f'exit {out.returncode}')
        return int(out.stdout.strip().split('=', 1)[1], 16)

    def _host_temperature(self, stat):
        """CPU temperature against the limits for this zone type; info-only off the Pi."""
        if not self._zones:
            _report(stat, Code.NONE, 'no thermal sensor on this host (VM or container?)')
            return stat

        if self._temp_zone:
            kind, path, warn, error = self._temp_zone
            try:
                temp = int(path.read_text()) / 1000.0
            except (OSError, ValueError) as exc:
                _report(stat, Code.CHECK_READ_FAILED, f'cannot read {kind}: {exc}')
                return stat
            _report(stat, _threshold(temp, warn, error, Code.HOST_HOT, Code.HOST_OVERHEATING),
                    f'{temp:.1f} C')
            stat.add('Temperature (C)', f'{temp:.1f}')
            stat.add('Thermal zone', kind)
            stat.add('Warn / error at (C)', f'{warn:.0f} / {error:.0f}')
            return stat

        readings = {}
        for kind, path in self._zones.items():
            try:
                readings[kind] = int(path.read_text()) / 1000.0
            except (OSError, ValueError):
                continue
        if not readings:
            _report(stat, Code.NONE, 'no readable thermal zone on this host')
            return stat
        kind, temp = max(readings.items(), key=lambda kv: kv[1])
        _report(stat, Code.NONE, f'{temp:.1f} C ({kind}, no limits known for it)')
        stat.add('Temperature (C)', f'{temp:.1f}')
        stat.add('Thermal zone', kind)
        stat.add('Warn / error at (C)', 'none: not in host.thermal_zone_types')
        return stat

    def _host_power(self, stat):
        """Under-voltage/throttling. Only current flags raise the level."""
        if self._throttle_source is None:
            _report(stat, Code.NONE,
                    'throttle flags unavailable on this host (not a Raspberry Pi)')
            return stat
        try:
            flags = self._read_throttled()
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            _report(stat, Code.CHECK_READ_FAILED,
                    f'cannot read throttle flags via {self._throttle_source[0]}: {exc}')
            return stat

        now = [(name, code) for bit, name, code in _THROTTLE_BITS if flags & bit]
        past = [name for bit, name, _ in _THROTTLE_BITS if flags & (bit << 16)]
        if now:
            _report(stat, now[0][1], ', '.join(name for name, _ in now))
        elif past:
            _report(stat, Code.NONE, 'OK now; since boot: ' + ', '.join(past))
        else:
            _report(stat, Code.NONE, 'OK')
        stat.add('Flags', f'0x{flags:x}')
        stat.add('Since boot', ', '.join(past) or 'none')
        stat.add('Source', self._throttle_source[0])
        return stat

    def _host_usb_power(self, stat):
        """USB over-current events the kernel has counted since this node started."""
        counts = _over_current_counts()
        ports = sorted(port for port, count in counts.items()
                       if count > self._usb_counts_at_start.get(port, 0))
        if ports:
            _report(stat, Code.HOST_USB_POWER_LOW, f'over-current on {", ".join(ports)}')
        else:
            _report(stat, Code.NONE, f'no over-current on {len(counts)} USB ports')
        return stat

    def _host_cpu(self, stat):
        """CPU use since the last update; warns on the average of the last few."""
        per_core = psutil.cpu_percent(None, percpu=True)
        percent = sum(per_core) / len(per_core) if per_core else 0.0
        self._cpu_recent.append(percent)
        average = sum(self._cpu_recent) / len(self._cpu_recent)
        _report(stat, Code.HOST_CPU_HIGH if average >= self._cpu_warn else Code.NONE,
                f'{percent:.0f}% CPU')
        stat.add('CPU usage (%)', f'{percent:.1f}')
        stat.add(f'Average of last {self._cpu_recent.maxlen} (%)', f'{average:.1f}')
        for i, core in enumerate(per_core):
            stat.add(f'Core {i} (%)', f'{core:.1f}')
        stat.add('Load average 1/5/15 min', ' / '.join(f'{v:.2f}' for v in os.getloadavg()))
        stat.add('Warn at (%)', f'{self._cpu_warn:g}')
        return stat

    def _host_memory(self, stat):
        mem = psutil.virtual_memory()
        _report(stat, _threshold(mem.percent, self._mem_warn, self._mem_error,
                                 Code.HOST_RAM_HIGH, Code.HOST_RAM_CRITICAL),
                f'{mem.percent:.0f}% used')
        stat.add('Used (%)', f'{mem.percent:.1f}')
        stat.add('Available (MiB)', f'{mem.available / 2**20:.0f}')
        stat.add('Total (MiB)', f'{mem.total / 2**20:.0f}')
        return stat

    def _host_disk(self, stat):
        try:
            disk = psutil.disk_usage(self._disk_path)
        except OSError as exc:
            _report(stat, Code.CHECK_READ_FAILED, f'cannot stat {self._disk_path}: {exc}')
            return stat
        _report(stat, Code.HOST_DISK_FULL if disk.percent >= self._disk_full else Code.NONE,
                f'{disk.percent:.0f}% used')
        stat.add('Path', self._disk_path)
        stat.add('Used (%)', f'{disk.percent:.1f}')
        stat.add('Free (GiB)', f'{disk.free / 2**30:.1f}')
        return stat


def main():
    rclpy.init()
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        _RUN_LOG.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
