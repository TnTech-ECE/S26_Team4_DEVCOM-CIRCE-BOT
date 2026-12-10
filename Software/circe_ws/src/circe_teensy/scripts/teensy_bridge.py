#!/usr/bin/env python3
"""
USB serial bridge between the Pi 5 and the CIRCE Teensy 4.0.

Teensy frames -> ROS topics (heartbeat, spool, ultrasonic, GPS, BMS) and ROS topics ->
Teensy frames (spool cmd, odom speed, heartbeat). Every frame is logged. No e-stop here
since 2026-12-03: the button cuts the motor controller, and odom_watchdog reports it on
/odom_watchdog/estop (cable_mission then sends /spool/cmd false). Protocol mirrors
include/protocol.h. Reconnects automatically if /dev/teensy goes away.

/spool/cmd (cable_mission.py, its only publisher: on once a goal runs and the rover moves, off
when it ends) is kept as the wanted spool state. The Teensy drops the arm whenever the link restarts, so the bridge re-sends
the last command when the Teensy's heartbeat disagrees with it, but never over a stall: a stall
stays latched until a new /spool/cmd true.

ODOM_SPEED (the Teensy turns the drum at this speed x 1.03 / wound radius) is the ground speed
of the cable exit point, not base_link's linear.x: the drum sits spool_offset_x behind
base_link, so a turn swings it sideways at angular.z * spool_offset_x, and the cable is laid
wherever it goes. Turning in place therefore pays cable out too, instead of dragging it.
Reversing (linear.x below -REWIND_MPS) sends linear.x alone, so the drum winds in no more
than the straight-line part. spool_speed_mode: linear_x restores the old behaviour.
"""

import datetime
import math
from pathlib import Path
import signal
import struct
import time

from circe_msgs.msg import SpoolStatus
from nav_msgs.msg import Odometry
import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, NavSatFix, NavSatStatus, PointCloud2, Range
from sensor_msgs_py import point_cloud2
import serial
from std_msgs.msg import Bool, Float32, UInt32, UInt8

# --- Protocol: mirror of include/protocol.h ---
MAX_FRAME = 64
FRAME_OVERHEAD = 4

MSG_TEENSY_HEARTBEAT = 0x01
MSG_ULTRASONIC = 0x20
MSG_GPS_FIX = 0x30
# 0x40 (MSG_ESTOP) and 0x12 (MSG_ESTOP_RESET) retired 2026-12-03 with the firmware e-stop.
MSG_SPOOL_STATUS = 0x41
MSG_BMS_STATUS = 0x50
MSG_BMS_CELLS = 0x51
MSG_PI_HEARTBEAT = 0x02
MSG_SPOOL_CMD = 0x10
MSG_ODOM_SPEED = 0x11
MSG_SPOOL_TEST = 0x13
MSG_SPOOL_SET_FULL = 0x14

BMS_MAX_CELLS = 24

# msg_id -> (name, struct format, field names), Teensy -> Pi only.
INCOMING = {
    MSG_TEENSY_HEARTBEAT: (
        'TEENSY_HEARTBEAT', '<IIIHHIBfB',
        ('counter', 'uptime_ms', 'rx_ok', 'rx_bad', 'tx_dropped', 'last_pi_counter',
         'spool_enabled', 'last_speed', 'flags')),
    MSG_ULTRASONIC: (
        'ULTRASONIC', '<BBHH',
        ('sensor_id', 'status', 'distance_mm', 'bad_frames')),
    MSG_GPS_FIX: (
        'GPS_FIX', '<iiffffIHBBB',
        ('lat_e7', 'lon_e7', 'alt_m', 'hdop', 'speed_mps', 'course_deg', 'fix_age_ms',
         'bad_sentences', 'satellites', 'fix_quality', 'status')),
    MSG_SPOOL_STATUS: (
        'SPOOL_STATUS', '<ffffiB',
        ('cable_on_m', 'radius_m', 'target_rad_s', 'measured_rad_s', 'encoder_counts', 'flags')),
    MSG_BMS_STATUS: (
        'BMS_STATUS', '<BHhHHHHHbbbBBBBB',
        ('bms_id', 'voltage_cv', 'current_ca', 'alarms', 'mode', 'cycles', 'capacity_ah',
         'bad_frames', 'temp_mos_c', 'temp_1_c', 'temp_2_c', 'soc_pct', 'cell_count',
         'battery_type', 'protocol_version', 'status')),
    MSG_BMS_CELLS: (
        'BMS_CELLS', f'<BB{BMS_MAX_CELLS}H',
        ('bms_id', 'count') + tuple(f'_cell{i}' for i in range(BMS_MAX_CELLS))),
}

ULTRASONIC_OK = 0
ULTRASONIC_OUT_OF_RANGE = 1
ULTRASONIC_TIMEOUT = 2
ULTRASONIC_MIN_M = 0.03
ULTRASONIC_MAX_M = 4.5

ENUMS = {
    ('ULTRASONIC', 'status'): {0: 'OK', 1: 'OUT_OF_RANGE', 2: 'TIMEOUT'},
    ('GPS_FIX', 'status'): {0: 'FIX', 1: 'NO_FIX', 2: 'NO_DATA'},
    ('BMS_STATUS', 'status'): {0: 'OK', 1: 'NO_DATA'},
    ('BMS_STATUS', 'battery_type'): {0: 'LiFePO4', 1: 'Li-ion', 2: 'LTO'},
}
GPS_STATUS_FIX = 0
GPS_STATUS_NO_DATA = 2
BMS_OK = 0
HB_PI_ALIVE = 1 << 0
SPOOL_FULL_FLAG = 1 << 2  # protocol.h SPOOL_FULL
SPOOL_STALL = 1 << 4
SPOOL_TEST = 1 << 5
# Below this (m/s) the rover counts as reversing: wind in at linear.x only. Teensy DEADBAND_MPS.
REWIND_MPS = 0.02
# A Teensy heartbeat this soon after a SPOOL_CMD may not reflect it yet.
SPOOL_CMD_SETTLE_S = 0.1
# How long after startup a latched /spool/cmd (cable_mission) is still taken.
SPOOL_REPLAY_S = 5.0
# One /spool/test move: one motor turn out and back, ENC_CPR (src/spool.cpp) counts.
SPOOL_TEST_COUNTS = 4000

# Bitmask names, bit 0 first.
HB_FLAGS = ('pi_alive', 'retired', 'spool_run')  # bit 1 was estop
SPOOL_FLAGS = ('run', 'at_reserve', 'full', 'saturated', 'stall', 'test', 'lagging')
# Logged as warnings when they come on; the other spool flags as info.
SPOOL_WARN_FLAGS = {
    'at_reserve': 'only the tied-off reserve is left; no more paying out',
    'saturated': 'rover is faster than the drum can follow',
    'lagging': 'drum falling behind its target; cable_mission slows the rover',
    'stall': ('drum lost track of its target; motor released. Check the encoder is '
              'plugged in. Only a new /spool/cmd true re-arms it'),
}
BMS_ALARMS = ('low_capacity', 'mos_overtemp', 'charge_overvoltage',
              'discharge_undervoltage', 'battery_overtemp', 'charge_overcurrent',
              'discharge_overcurrent', 'cell_imbalance', 'box_overtemp',
              'battery_undertemp', 'cell_overvoltage', 'cell_undervoltage',
              'protection_309_a', 'protection_309_b')
BMS_MODE = ('charge_on', 'discharge_on', 'balancing', 'battery_dropped')
BITS = {
    ('TEENSY_HEARTBEAT', 'flags'): HB_FLAGS,
    ('SPOOL_STATUS', 'flags'): SPOOL_FLAGS,
    ('BMS_STATUS', 'alarms'): BMS_ALARMS,
    ('BMS_STATUS', 'mode'): BMS_MODE,
}

# BMS alarm -> BatteryState health, most serious first.
BMS_HEALTH = (
    ({'mos_overtemp', 'battery_overtemp', 'box_overtemp'},
     BatteryState.POWER_SUPPLY_HEALTH_OVERHEAT),
    ({'charge_overvoltage', 'cell_overvoltage'},
     BatteryState.POWER_SUPPLY_HEALTH_OVERVOLTAGE),
    ({'discharge_undervoltage', 'cell_undervoltage'},
     BatteryState.POWER_SUPPLY_HEALTH_DEAD),
    ({'battery_undertemp'}, BatteryState.POWER_SUPPLY_HEALTH_COLD),
)
BMS_TECHNOLOGY = {0: BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE,
                  1: BatteryState.POWER_SUPPLY_TECHNOLOGY_LION}

FMT_PI_HEARTBEAT = '<I'
FMT_SPOOL_CMD = '<B'
FMT_ODOM_SPEED = '<f'


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else crc << 1
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx = 0
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > len(data):
            raise ValueError('malformed COBS block')
        out += data[i:i + code - 1]
        i += code - 1
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def bit_names(value: int, names) -> list:
    out = [n for i, n in enumerate(names) if value & (1 << i)]
    unknown = value & ~((1 << len(names)) - 1)
    if unknown:
        out.append(f'0x{unknown:x}')
    return out


def payout_speed(vx, vy, wz, offset_x, mode='exit_point'):
    """Cable speed for ODOM_SPEED, m/s, + = paying out (see the module docstring)."""
    if mode == 'linear_x' or vx < -REWIND_MPS:
        return vx
    return math.hypot(vx, vy + wz * offset_x)


def build_frame(msg_id: int, seq: int, payload: bytes) -> bytes:
    body = bytes([msg_id, seq & 0xFF]) + payload
    return cobs_encode(body + struct.pack('<H', crc16(body))) + b'\x00'


class TeensyBridge(Node):

    def __init__(self):
        super().__init__('teensy_bridge')
        self._port_name = self.declare_parameter('port', '/dev/teensy').value
        odom_topic = self.declare_parameter('odom_topic', '/odometry/filtered').value
        # 'exit_point' (cable exit point ground speed) or 'linear_x' (the old base_link speed).
        self._spool_mode = self.declare_parameter('spool_speed_mode', 'exit_point').value
        if self._spool_mode not in ('exit_point', 'linear_x'):
            raise ValueError("spool_speed_mode must be 'exit_point' or 'linear_x'")
        # Drum position along base_link x (circe_cable_spool.urdf.xacro spool_mount_x).
        self._spool_offset_x = float(self.declare_parameter('spool_offset_x', -0.159).value)
        # Multipliers on the speed sent as ODOM_SPEED (on top of the firmware's OVERSPEED
        # 1.03): > 1 pays out faster than the rover drives, so the cable never pulls; < 1
        # winds in slower than the rover backs up, for the same reason.
        self._payout_gain = float(self.declare_parameter('spool_payout_gain', 1.07).value)
        self._windin_gain = float(self.declare_parameter('spool_windin_gain', 0.92).value)
        if not (1.0 <= self._payout_gain <= 1.5 and 0.5 <= self._windin_gain <= 1.0):
            raise ValueError('spool_payout_gain must be 1.0-1.5 and spool_windin_gain 0.5-1.0')
        self.get_logger().info(
            'spool speed: payout x%.2f, wind-in x%.2f (x1.03 more in the firmware: '
            'payout %.2f, wind-in %.2f of the rover speed)'
            % (self._payout_gain, self._windin_gain, self._payout_gain * 1.03,
               self._windin_gain * 1.03))
        heartbeat_hz = self.declare_parameter('heartbeat_hz', 1.0).value
        log_file = self.declare_parameter('log_file', '').value
        self._gps_frame = self.declare_parameter('gps_frame', 'gps_link').value
        self._gps_sigma_per_hdop = self.declare_parameter('gps_sigma_per_hdop', 2.5).value
        us_topics = self.declare_parameter(
            'ultrasonic_topics', ['/ultrasonic/sensor_0', '/ultrasonic/sensor_1']).value
        self._us_frames = self.declare_parameter(
            'ultrasonic_frames', ['ultrasonic_0_link', 'ultrasonic_1_link']).value
        self._us_fov = self.declare_parameter('ultrasonic_fov_rad', 1.047).value
        if len(us_topics) != len(self._us_frames):
            raise ValueError('ultrasonic_topics and ultrasonic_frames differ in length')
        # Moving average: published = w * new + (1 - w) * previous published.
        self._us_ema_w = float(self.declare_parameter('ultrasonic_ema_new_weight', 0.9).value)
        if not 0.0 < self._us_ema_w <= 1.0:
            raise ValueError('ultrasonic_ema_new_weight must be in (0, 1]')
        self._us_ema_reset_s = float(self.declare_parameter('ultrasonic_ema_reset_s', 0.5).value)
        raw_suffix = self.declare_parameter('ultrasonic_raw_suffix', '/raw').value
        cloud_suffix = self.declare_parameter('ultrasonic_cloud_suffix', '/points').value
        self._us_cloud_fov = float(self.declare_parameter('ultrasonic_cloud_fov_rad', 0.35).value)
        self._us_cloud_n = max(1, int(self.declare_parameter('ultrasonic_cloud_points', 5).value))
        self._us_cloud_min_ok = max(
            1, int(self.declare_parameter('ultrasonic_cloud_min_ok', 2).value))
        self._us_silent_s = float(self.declare_parameter('ultrasonic_silent_s', 0.6).value)
        battery_topics = self.declare_parameter(
            'battery_topics', ['/battery/bms_0', '/battery/bms_1']).value
        self._battery_frame = self.declare_parameter('battery_frame', 'base_link').value
        self._teensy_timeout = self.declare_parameter('teensy_timeout_s', 3.0).value

        if not log_file:
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            log_file = f'~/circe_logs/teensy_rx_{stamp}.txt'
        log_path = Path(log_file).expanduser()
        log_path.parent.mkdir(parents=True, exist_ok=True)
        # Line-buffered so the log survives the node being killed.
        self._log = open(log_path, 'a', buffering=1)
        self.get_logger().info(f'Logging Teensy frames to {log_path}')

        self._port = None
        self._rx = bytearray()
        self._synced = False
        self._expected_seq = None
        self._tx_seq = 0
        self._pi_counter = 0
        self._connected = None
        self._pi_alive = None
        self._last_teensy_hb = None
        self._spool_flags = 0
        self._spool_want = None       # last /spool/cmd; None = none yet
        self._spool_sent_at = 0.0     # monotonic time of the last SPOOL_CMD frame
        self._hb_spool_enabled = None  # from the latest TEENSY_HEARTBEAT on this connection
        self._hb_flags = 0
        self._hb_at = 0.0
        self._test_start = None  # encoder_counts when the bench test began
        self._full_sent = None   # monotonic time of the last /spool/full true, until confirmed
        self._test_peak = 0
        self._bms_cells = [[] for _ in battery_topics]
        self._bms_alarms = [0 for _ in battery_topics]

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_connected = self.create_publisher(Bool, '/teensy/connected', latched)
        self._pub_heartbeat = self.create_publisher(UInt32, '/teensy/heartbeat', 10)
        self._pub_pi_alive = self.create_publisher(Bool, '/teensy/pi_alive', latched)
        self._pub_cable = self.create_publisher(Float32, '/spool/cable_remaining', 10)
        self._pub_spool = self.create_publisher(SpoolStatus, '/spool/status', 10)
        self._pub_gps = self.create_publisher(NavSatFix, '/gps/fix', 10)
        self._pub_satellites = self.create_publisher(UInt8, '/gps/satellites', 10)
        self._pub_us = [self.create_publisher(Range, t, 10) for t in us_topics]
        self._pub_us_raw = ([self.create_publisher(Range, t + raw_suffix, 10) for t in us_topics]
                            if raw_suffix else None)
        self._pub_us_cloud = ([self.create_publisher(PointCloud2, t + cloud_suffix, 10)
                               for t in us_topics] if cloud_suffix else None)
        n_us = len(us_topics)
        self._us_ema = [None] * n_us          # filtered distance, None = restart the average
        self._us_ema_at = [0.0] * n_us        # monotonic time of the last OK reading
        self._us_ok_run = [0] * n_us          # consecutive OK readings
        self._us_rx_at = [None] * n_us        # monotonic time of the last reading of any kind
        self._us_cloud_full = [False] * n_us  # last cloud sent had points
        self._pub_battery = [self.create_publisher(BatteryState, t, 10)
                             for t in battery_topics]
        self._set_connected(False)

        # Volatile: hears cable_mission's latched publisher (the only one since 2026-11-16)
        # and any volatile one, e.g. `ros2 topic pub` by hand. (BEST_AVAILABLE would pick
        # TRANSIENT_LOCAL here, since the bridge starts before any publisher exists, and
        # then never hear a volatile publisher.)
        self.create_subscription(Bool, '/spool/cmd', self._on_spool_cmd, 10)
        # Plus, just after startup, a latched one, so a restarted bridge gets cable_mission's
        # current state. Volatile publishers can't match it; that mismatch is expected.
        self._spool_replay = self.create_subscription(
            Bool, '/spool/cmd', self._on_spool_replay, latched,
            event_callbacks=SubscriptionEventCallbacks(incompatible_qos=lambda _: None))
        self._spool_replay_timer = self.create_timer(SPOOL_REPLAY_S, self._end_spool_replay)
        self.create_subscription(Bool, '/spool/test', self._on_spool_test, 10)
        # true = the drum holds the full 100 m again (re-spooled / bench test). The Teensy only
        # accepts it while the spool is disarmed and still.
        self.create_subscription(Bool, '/spool/full', self._on_spool_full, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        self.create_timer(0.01, self._poll)
        if self._pub_us_cloud:
            self.create_timer(0.2, self._us_cloud_watchdog)
        self.create_timer(1.0 / heartbeat_hz, self._send_heartbeat)
        self.create_timer(1.0, self._connect)
        self._connect()


    def _set_connected(self, connected):
        if connected != self._connected:
            self._connected = connected
            self._pub_connected.publish(Bool(data=connected))

    def _set_pi_alive(self, alive):
        if alive != self._pi_alive:
            self._pi_alive = alive
            self._pub_pi_alive.publish(Bool(data=alive))

    def _connect(self):
        if self._port is not None:
            # Port open but firmware silent.
            stale = (self._last_teensy_hb is None or
                     time.monotonic() - self._last_teensy_hb > self._teensy_timeout)
            if stale and self._connected:
                self._write_log('TEENSY_SILENT')
                self.get_logger().warning(
                    f'{self._port_name} open but no Teensy heartbeat for '
                    f'{self._teensy_timeout:.0f} s')
            if stale:
                self._set_connected(False)
            return
        try:
            # Non-blocking reads; write_timeout keeps a stuck Teensy from stalling us.
            self._port = serial.Serial(self._port_name, timeout=0, write_timeout=0.05)
        except (serial.SerialException, OSError) as e:
            self.get_logger().warning(
                f'Cannot open {self._port_name} ({e}); retrying every 1 s. '
                'Is the Teensy plugged into this machine?', throttle_duration_sec=10.0)
            return
        self._port.reset_input_buffer()
        self._rx.clear()
        self._synced = False
        self._expected_seq = None
        self._last_teensy_hb = None
        self._hb_spool_enabled = None
        self._write_log(f'CONNECTED {self._port_name}')
        self.get_logger().info(f'Connected to {self._port_name}')

    def _disconnect(self, reason):
        try:
            self._port.close()
        except (serial.SerialException, OSError):
            pass
        self._port = None
        self._set_connected(False)
        self._write_log(f'DISCONNECTED {reason}')
        self.get_logger().warning(f'Lost {self._port_name}: {reason}; retrying every 1 s')


    def _poll(self):
        if self._port is None:
            return
        try:
            data = self._port.read(self._port.in_waiting or 1)
        except (serial.SerialException, OSError) as e:
            self._disconnect(e)
            return
        if not data:
            return
        self._rx += data
        while True:
            end = self._rx.find(b'\x00')
            if end < 0:
                break
            encoded = bytes(self._rx[:end])
            del self._rx[:end + 1]
            if not self._synced:
                # Skip the partial frame before the first delimiter.
                self._synced = True
                continue
            if encoded:
                self._handle_encoded(encoded)
        if len(self._rx) > 2 * MAX_FRAME:
            self._write_log(f'BAD_OVERFLOW len={len(self._rx)}')
            self._rx.clear()
            self._synced = False

    def _handle_encoded(self, encoded):
        try:
            frame = cobs_decode(encoded)
        except ValueError:
            self._write_log(f'BAD_COBS raw={encoded.hex()}')
            return
        if len(frame) < FRAME_OVERHEAD or len(frame) > MAX_FRAME:
            self._write_log(f'BAD_LENGTH len={len(frame)} raw={frame.hex()}')
            return
        body, (crc,) = frame[:-2], struct.unpack('<H', frame[-2:])
        if crc16(body) != crc:
            self._write_log(f'BAD_CRC raw={frame.hex()}')
            return

        msg_id, seq, payload = body[0], body[1], body[2:]
        if self._expected_seq is not None and seq != self._expected_seq:
            self._write_log(f'DROPPED {(seq - self._expected_seq) & 0xFF}')
        self._expected_seq = (seq + 1) & 0xFF

        if msg_id not in INCOMING:
            self._write_log(f'UNKNOWN id=0x{msg_id:02x} seq={seq} payload={payload.hex()}')
            return
        name, fmt, fields = INCOMING[msg_id]
        if len(payload) != struct.calcsize(fmt):
            self._write_log(f'BAD_PAYLOAD {name} seq={seq} len={len(payload)}')
            return
        raw = struct.unpack(fmt, payload)
        if msg_id == MSG_BMS_CELLS:
            count = min(raw[1], BMS_MAX_CELLS)
            values = {'bms_id': raw[0], 'count': count, 'cell_mv': list(raw[2:2 + count])}
        else:
            values = dict(zip(fields, raw))
        text = ' '.join(f'{k}={self._format(name, k, v)}' for k, v in values.items())
        self._write_log(f'{name} seq={seq} {text}')

        if msg_id == MSG_TEENSY_HEARTBEAT:
            self._last_teensy_hb = self._hb_at = time.monotonic()
            self._hb_spool_enabled = bool(values['spool_enabled'])
            self._hb_flags = values['flags']
            self._set_connected(True)
            self._pub_heartbeat.publish(UInt32(data=values['counter']))
            self._set_pi_alive(bool(values['flags'] & HB_PI_ALIVE))
        elif msg_id == MSG_SPOOL_STATUS:
            self._pub_cable.publish(Float32(data=values['cable_on_m']))
            self._publish_spool(values)
        elif msg_id == MSG_GPS_FIX:
            self._publish_gps(values)
        elif msg_id == MSG_ULTRASONIC:
            self._publish_ultrasonic(values)
        elif msg_id == MSG_BMS_CELLS:
            if self._check_bms_id(values['bms_id']):
                self._bms_cells[values['bms_id']] = values['cell_mv']
        elif msg_id == MSG_BMS_STATUS:
            if self._check_bms_id(values['bms_id']):
                self._publish_battery(values)

    def _publish_spool(self, v):
        flags = v['flags']
        msg = SpoolStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.cable_on_m = v['cable_on_m']
        msg.radius_m = v['radius_m']
        msg.target_rad_s = v['target_rad_s']
        msg.measured_rad_s = v['measured_rad_s']
        # Field names match SPOOL_FLAGS; 'test' is not in the message.
        for bit, name in enumerate(SPOOL_FLAGS):
            if name != 'test':
                setattr(msg, name, bool(flags & (1 << bit)))
        self._pub_spool.publish(msg)
        self._check_spool_full(v)

        changed = flags ^ self._spool_flags
        self._spool_flags = flags
        for bit, name in enumerate(SPOOL_FLAGS):
            if not changed & (1 << bit) or name == 'test':
                continue
            if flags & (1 << bit):
                if name in SPOOL_WARN_FLAGS:
                    self.get_logger().warning(f'Spool {name}: {SPOOL_WARN_FLAGS[name]}')
                else:
                    self.get_logger().info(f'Spool {name} on')
            else:
                self.get_logger().info(f'Spool {name} off')
        self._track_spool_test(bool(flags & SPOOL_TEST), v['encoder_counts'])
        self._keep_spool_cmd(flags)

    def _keep_spool_cmd(self, flags):
        # Decided on SPOOL_STATUS, not the heartbeat: frames arrive in order, so this frame's
        # stall flag is at least as new as the heartbeat's spool_enabled. A stall disarms
        # first and reports second, so deciding on the heartbeat could re-arm over it.
        want = self._spool_want
        if want is None or self._hb_spool_enabled is None or self._hb_spool_enabled == want:
            return
        if self._hb_at - self._spool_sent_at < SPOOL_CMD_SETTLE_S:
            return  # heartbeat may predate the last command; wait for the next one
        if not self._hb_flags & HB_PI_ALIVE:
            return  # the Teensy would refuse the arm
        if want and flags & SPOOL_STALL:
            return  # latched until a new /spool/cmd true
        self.get_logger().warning(
            f'Teensy reports the spool {"disarmed" if want else "armed"} but the last '
            f'/spool/cmd was {str(want).lower()}: re-sending it (Teensy link restarted?)')
        self._send_spool_cmd(want)

    def _track_spool_test(self, testing, counts):
        # Summarise a /spool/test move: the encoder should go out one turn and come back.
        if testing:
            if self._test_start is None:
                self._test_start = counts
                self._test_peak = 0
                self.get_logger().info('Spool test started: the drum must turn to PAY OUT first')
            moved = counts - self._test_start
            if abs(moved) > abs(self._test_peak):
                self._test_peak = moved
            return
        if self._test_start is None:
            return
        peak, end = self._test_peak, counts - self._test_start
        self._test_start = None
        text = (f'Spool test done: encoder went {peak:+d} counts and ended {end:+d} from '
                f'the start (expect about +{SPOOL_TEST_COUNTS} and 0)')
        if peak > SPOOL_TEST_COUNTS // 2 and abs(end) < SPOOL_TEST_COUNTS // 20:
            self.get_logger().info(text)
        elif peak < -SPOOL_TEST_COUNTS // 2:
            self.get_logger().error(
                f'{text}. Encoder and steps disagree: fix ENC_PER_STEP_SIGN in '
                'src/spool.cpp before arming the spool')
        else:
            self.get_logger().warning(
                f'{text}. Encoder unplugged, lost steps, or the test was cut short')

    def _check_bms_id(self, bid):
        if bid < len(self._pub_battery):
            return True
        self.get_logger().warning(
            f'BMS frame from bms_id {bid}, but battery_topics has only '
            f'{len(self._pub_battery)} entries', throttle_duration_sec=10.0)
        return False

    def _publish_battery(self, v):
        bid = v['bms_id']
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._battery_frame
        nan = float('nan')
        msg.charge = msg.capacity = nan
        if v['status'] != BMS_OK:
            msg.present = False
            msg.voltage = msg.current = msg.temperature = msg.percentage = nan
            msg.design_capacity = nan
            self._pub_battery[bid].publish(msg)
            return

        alarms = v['alarms']
        if alarms != self._bms_alarms[bid]:
            names = bit_names(alarms, BMS_ALARMS)
            self.get_logger().warning(
                f'BMS {bid} alarms: {", ".join(names) or "cleared"}')
            self._bms_alarms[bid] = alarms

        msg.present = True
        msg.voltage = v['voltage_cv'] / 100.0
        msg.current = v['current_ca'] / 100.0
        msg.temperature = float(max(v['temp_1_c'], v['temp_2_c']))
        msg.percentage = v['soc_pct'] / 100.0
        msg.design_capacity = float(v['capacity_ah']) if v['capacity_ah'] else nan
        msg.power_supply_technology = BMS_TECHNOLOGY.get(
            v['battery_type'], BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN)
        if msg.current > 0.05:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        elif msg.current < -0.05:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        elif v['soc_pct'] >= 100:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_FULL
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING

        set_alarms = set(bit_names(alarms, BMS_ALARMS)) - {'low_capacity'}
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        if set_alarms:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNSPEC_FAILURE
            for bits, health in BMS_HEALTH:
                if set_alarms & bits:
                    msg.power_supply_health = health
                    break
        msg.cell_voltage = [mv / 1000.0 for mv in self._bms_cells[bid]]
        self._pub_battery[bid].publish(msg)

    def _publish_ultrasonic(self, v):
        sid = v['sensor_id']
        if sid >= len(self._pub_us):
            self.get_logger().warning(
                f'ULTRASONIC from sensor_id {sid}, but ultrasonic_topics has only '
                f'{len(self._pub_us)} entries', throttle_duration_sec=10.0)
            return
        now = time.monotonic()
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._us_frames[sid]
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self._us_fov
        msg.min_range = ULTRASONIC_MIN_M
        msg.max_range = ULTRASONIC_MAX_M
        distance = v['distance_mm'] / 1000.0
        status = v['status']
        if status == ULTRASONIC_OK:
            msg.range = distance
            msg.variance = (0.01 + 0.003 * distance) ** 2
        elif status == ULTRASONIC_OUT_OF_RANGE:
            msg.range = float('-inf') if distance < ULTRASONIC_MIN_M else float('inf')
        else:
            # Sensor silent: NaN so it can't read as a clear path.
            msg.range = float('nan')
        self._us_rx_at[sid] = now
        if self._pub_us_raw:
            self._pub_us_raw[sid].publish(msg)

        # Moving average over OK readings only. Anything else (out of range, silent) or a
        # gap longer than ultrasonic_ema_reset_s restarts it, so an old distance never
        # leaks into a new one.
        if status == ULTRASONIC_OK:
            prev = self._us_ema[sid]
            if prev is None or now - self._us_ema_at[sid] > self._us_ema_reset_s:
                prev = distance
            filt = self._us_ema_w * distance + (1.0 - self._us_ema_w) * prev
            self._us_ema[sid] = filt
            self._us_ema_at[sid] = now
            self._us_ok_run[sid] += 1
            msg.range = filt
            msg.variance = (0.01 + 0.003 * filt) ** 2
        else:
            self._us_ema[sid] = None
            self._us_ok_run[sid] = 0
        self._pub_us[sid].publish(msg)
        self._publish_us_cloud(sid, msg)

    def _publish_us_cloud(self, sid, rng):
        """Obstacle points for the costmaps' ultrasonic_layer, in the sensor's frame.

        A short arc at the filtered range across ultrasonic_cloud_fov_rad (narrower than
        the beam, so one echo does not block the whole width in front of the rover), only
        after ultrasonic_cloud_min_ok OK readings in a row. Otherwise an EMPTY cloud: the
        costmap keeps using the last cloud it got, so silence must be sent explicitly.
        How far out it marks is the costmap's obstacle_max_range.
        """
        if not self._pub_us_cloud:
            return
        pts = []
        if self._us_ok_run[sid] >= self._us_cloud_min_ok and math.isfinite(rng.range):
            n, half = self._us_cloud_n, self._us_cloud_fov / 2.0
            for i in range(n):
                a = 0.0 if n == 1 else -half + 2.0 * half * i / (n - 1)
                pts.append((rng.range * math.cos(a), rng.range * math.sin(a), 0.0))
        self._pub_us_cloud[sid].publish(point_cloud2.create_cloud_xyz32(rng.header, pts))
        self._us_cloud_full[sid] = bool(pts)

    def _us_cloud_watchdog(self):
        """Clear a sensor's points once its readings stop (Teensy unplugged, sensor off)."""
        now = time.monotonic()
        for sid in range(len(self._pub_us_cloud)):
            at = self._us_rx_at[sid]
            if at is not None and now - at < self._us_silent_s:
                continue
            if self._us_cloud_full[sid] or at is not None:
                self._us_ema[sid] = None
                self._us_ok_run[sid] = 0
                self._us_rx_at[sid] = None
                rng = Range()
                rng.header.stamp = self.get_clock().now().to_msg()
                rng.header.frame_id = self._us_frames[sid]
                rng.range = float('nan')
                self._publish_us_cloud(sid, rng)

    def _publish_gps(self, v):
        # Silent while the GPS sends nothing, so a stopped topic means no data.
        if v['status'] != GPS_STATUS_NO_DATA:
            self._pub_satellites.publish(UInt8(data=v['satellites']))
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._gps_frame
        msg.status.service = (NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS
                              | NavSatStatus.SERVICE_GALILEO)
        if v['status'] != GPS_STATUS_FIX:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = msg.longitude = msg.altitude = float('nan')
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
            self._pub_gps.publish(msg)
            return
        msg.status.status = (NavSatStatus.STATUS_SBAS_FIX if v['fix_quality'] == 2
                             else NavSatStatus.STATUS_FIX)
        msg.latitude = v['lat_e7'] / 1e7
        msg.longitude = v['lon_e7'] / 1e7
        # MSL altitude, not ellipsoid.
        msg.altitude = float(v['alt_m'])
        sigma = max(v['hdop'], 0.5) * self._gps_sigma_per_hdop
        msg.position_covariance = [sigma ** 2, 0.0, 0.0,
                                   0.0, sigma ** 2, 0.0,
                                   0.0, 0.0, (2.0 * sigma) ** 2]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self._pub_gps.publish(msg)

    @staticmethod
    def _format(name, field, value):
        if (name, field) in ENUMS:
            return ENUMS[(name, field)].get(value, value)
        if (name, field) in BITS:
            return '|'.join(bit_names(value, BITS[(name, field)])) or '-'
        if isinstance(value, list):
            return ','.join(str(x) for x in value)
        if field.endswith('_e7'):
            return f'{value / 1e7:.7f}'
        return f'{value:.3f}' if isinstance(value, float) else str(value)


    def _send(self, msg_id, payload):
        if self._port is None:
            return
        try:
            self._port.write(build_frame(msg_id, self._tx_seq, payload))
        except serial.SerialTimeoutException:
            self.get_logger().warning('Teensy not reading; dropped a frame',
                                      throttle_duration_sec=5.0)
            return
        except (serial.SerialException, OSError) as e:
            self._disconnect(e)
            return
        self._tx_seq = (self._tx_seq + 1) & 0xFF

    def _send_heartbeat(self):
        self._send(MSG_PI_HEARTBEAT, struct.pack(FMT_PI_HEARTBEAT, self._pi_counter))
        self._pi_counter = (self._pi_counter + 1) & 0xFFFFFFFF

    def _on_spool_cmd(self, msg):
        # Every message is sent, even a repeat: an explicit true also clears a stall.
        self._spool_want = msg.data
        self.get_logger().info(
            f'/spool/cmd {str(msg.data).lower()}: {"arming" if msg.data else "disarming"} '
            'the spool')
        self._send_spool_cmd(msg.data)

    def _on_spool_replay(self, msg):
        if self._spool_want is None:  # a live message wins; this is the same one, or older
            self.get_logger().info('Latched /spool/cmd from before this bridge started:')
            self._on_spool_cmd(msg)

    def _end_spool_replay(self):
        self.destroy_timer(self._spool_replay_timer)
        self.destroy_subscription(self._spool_replay)

    def _send_spool_cmd(self, on):
        self._send(MSG_SPOOL_CMD, struct.pack(FMT_SPOOL_CMD, 1 if on else 0))
        self._spool_sent_at = time.monotonic()

    def _on_spool_test(self, msg):
        if msg.data:
            self._send(MSG_SPOOL_TEST, b'')

    def _on_spool_full(self, msg):
        if not msg.data:
            return
        if self._hb_spool_enabled:
            self.get_logger().warning(
                '/spool/full true while the spool is armed: the Teensy will ignore it. '
                'Send /spool/cmd false first.')
        if self._spool_flags & SPOOL_FULL_FLAG:
            self.get_logger().info('/spool/full true: the spool already reads full')
            return
        self.get_logger().info('/spool/full true: setting the cable count to full')
        self._full_sent = time.monotonic()
        self._send(MSG_SPOOL_SET_FULL, b'')

    def _check_spool_full(self, v):
        # Confirm /spool/full from the next statuses, or say why it did not take.
        if self._full_sent is None:
            return
        if v['flags'] & SPOOL_FULL_FLAG:
            self.get_logger().info(f'Spool cable count set to full ({v["cable_on_m"]:.1f} m)')
            self._full_sent = None
        elif time.monotonic() - self._full_sent > 1.5:
            self.get_logger().warning(
                'Teensy did not set the spool to full: it must be disarmed (/spool/cmd false) '
                'and stopped, with no /spool/test running')
            self._full_sent = None

    def _on_odom(self, msg):
        t = msg.twist.twist
        v = payout_speed(t.linear.x, t.linear.y, t.angular.z, self._spool_offset_x,
                         self._spool_mode)
        v *= self._payout_gain if v > 0.0 else self._windin_gain
        self._send(MSG_ODOM_SPEED, struct.pack(FMT_ODOM_SPEED, v))


    def _write_log(self, line):
        stamp = datetime.datetime.now().isoformat(timespec='milliseconds')
        self._log.write(f'{stamp} {line}\n')

    def destroy_node(self):
        if self._port is not None:
            self._port.close()
        self._log.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = TeensyBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ignore a second Ctrl-C during shutdown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
