#!/usr/bin/env python3
"""
circesoft_storage.py - saves the telemetry CirceSoft receives from CirceBot.

In case of unforeseen circumstances or loss of communication, this data can help find CirceBot's last location.

There are two file types:

1. current_values.json  (--save-file)
   A single JSON file holding the LATEST telemetry, using the same keys the
   original CirceSoft backend wrote, so the existing frontend / backend code
   can keep reading it.  It is rewritten --save-hz times per second, using a
   temp file + atomic rename so a reader never sees a half-written file.

2. telemetry log  (--log-file)
   A CSV that gets one row for EVERY telemetry message received, with receive
   time and one-way latency.  Useful for checking the rate / latency /
   packet-loss requirements after a test run.  Appends if the file exists.

"""
import csv
import json
import logging
import os
import time

try:  # generated next to this file:  protoc --python_out=. -I ../proto ../proto/*.proto
    import CirceBot2CirceSoft_pb2 as up
except ImportError:  # or from the built circe_comm package (colcon build, then source install/setup.bash)
    from circe_comm.pb import up

log = logging.getLogger("circesoft_storage")

LOG_COLUMNS = [
    "rx_time_unix_ms", "tx_timestamp_unix_ms", "rtt_ms", "sequence_number",
    "x_m", "y_m", "z_m", "vx_mps", "vy_mps", "vz_mps", "heading_deg",
    "cable_remaining_m", "battery_percent", "error_code", "error_message",
    "gps_enabled", "gps_fix_valid", "latitude_deg", "longitude_deg", "altitude_m",
    "navigation_status", "cable_dispense_status", "active_path_id", "current_waypoint_id",
    "loaded_path_id", "loaded_waypoint_count", "gps_ever_fixed", "gps_fix_age_s",
    "downlink_received", "downlink_missing", "last_command", "last_command_accepted",
]


def to_current_values(m, cable_command=None):
    """
    CirceBot2CirceSoft message -> dict with the original current_values.json keys, plus new ones.

    cableDispenseCommand used to be what CirceSoft last SENT.  The robot now decides, so it is what the
    robot is doing (the same as cableDispenseStatus); the argument is kept only so old callers still work.
    """
    gps = m.gps_status
    return {
        "X_ECI": m.current_position.x_m,
        "Y_ECI": m.current_position.y_m,
        "Z_ECI": m.current_position.z_m,
        "Vx_ECI": m.current_velocity.vx_mps,
        "Vy_ECI": m.current_velocity.vy_mps,
        "Vz_ECI": m.current_velocity.vz_mps,
        "Heading": m.heading_deg,
        "cableRemaining_m": m.cable_remaining_m,
        "percentBatteryRemaining": m.battery_percent,
        "errorCode": int(m.error_code),
        "cableDispenseStatus": m.cable_dispense_status == up.CABLE_DISPENSING,
        "cableDispenseCommand": m.cable_dispense_status == up.CABLE_DISPENSING,
        "SequenceNum": m.sequence_number,
        "isMoving": m.navigation_status in (up.NAVIGATION_FOLLOWING_PATH, up.NAVIGATION_MOVING_TO_WAYPOINT),
        # ---- added for the real robot (old readers ignore unknown keys) ----
        "NavigationStatus": up.NavigationStatus.Name(m.navigation_status).replace("NAVIGATION_", ""),
        "ReadyToStart": m.navigation_status == up.NAVIGATION_READY,
        "LoadedPathId": m.loaded_path_id,
        "LoadedWaypointCount": m.loaded_waypoint_count,
        "ActivePathId": m.active_path_id,
        "CurrentWaypointId": m.current_waypoint_id,
        "GpsEnabled": gps.gps_enabled,
        "GpsFixValid": gps.gps_fix_valid,
        "GpsEverFixed": gps.gps_ever_fixed,
        "GpsLatitude": gps.latitude_deg,
        "GpsLongitude": gps.longitude_deg,
        "GpsAltitude": gps.altitude_m,
        "GpsFixAgeSeconds": gps.gps_fix_age_s,
        "BatteryValid": m.battery_valid,
        "CableValid": m.cable_valid,
        "EstopActive": m.estop_active,
        "ErrorMessage": m.error_message,
        "LastCommand": m.last_command.command if m.HasField("last_command") else "",
        "LastCommandAccepted": m.last_command.accepted if m.HasField("last_command") else False,
        "LastCommandReason": m.last_command.reason if m.HasField("last_command") else "",
        "DownlinkMissing": m.downlink_missing,
    }


class TelemetrySaver:
    def __init__(self, json_path="current_values.json", log_path="", save_hz=5.0):
        self.json_path = json_path
        self.log_path = log_path
        self.period = 1.0 / save_hz if save_hz > 0 else 0.0
        self.cable_command = False   # unused: the robot decides when to lay cable
        self.rows = 0
        self._last_json = 0.0
        self._json_fail = 0
        self._csv_file = None
        self._csv = None
        self._last_flush = time.monotonic()
        if self.log_path:
            self._open_log()

    # ---- hooks called by circesoft_comm.py ---------------------------------
    def note_command(self, msg):
        """Kept for circesoft_comm.py; cableDispenseCommand now comes from telemetry (the robot decides)."""

    def on_telemetry(self, m, latency_ms):
        now = time.monotonic()
        if self.json_path and now - self._last_json >= self.period:
            self._last_json = now
            self._write_json(m)
        if self._csv:
            self._write_row(m, latency_ms)
            if now - self._last_flush >= 1.0:
                self._csv_file.flush()
                self._last_flush = now

    def summary(self):
        parts = []
        if self.json_path:
            parts.append("%s @ %g Hz" % (self.json_path, 1.0 / self.period if self.period else 0))
        if self.log_path:
            parts.append("log %s (%d rows)" % (self.log_path, self.rows))
        return "  |  ".join(parts) if parts else "off"

    def close(self):
        if self._csv_file:
            self._csv_file.close()
            self._csv_file = None

    # ---- internals ---------------------------------------------------------
    def _write_json(self, m):
        tmp = self.json_path + ".tmp"
        try:
            with open(tmp, "w") as f:
                json.dump(to_current_values(m, self.cable_command), f, indent=4)
            os.replace(tmp, self.json_path)  # atomic on the same drive
            self._json_fail = 0
        except OSError as e:
            # On Windows the rename fails if another program has the file open.
            self._json_fail += 1
            if self._json_fail == 1 or self._json_fail % 50 == 0:
                log.warning("Could not write %s (%s); will retry", self.json_path, e)

    def _open_log(self):
        new = not os.path.exists(self.log_path) or os.path.getsize(self.log_path) == 0
        self._csv_file = open(self.log_path, "a", newline="")
        self._csv = csv.writer(self._csv_file)
        if new:
            self._csv.writerow(LOG_COLUMNS)

    def _write_row(self, m, latency_ms):
        g = m.gps_status
        self._csv.writerow([
            int(time.time() * 1000), m.timestamp_unix_ms, "%.1f" % latency_ms, m.sequence_number,
            m.current_position.x_m, m.current_position.y_m, m.current_position.z_m,
            m.current_velocity.vx_mps, m.current_velocity.vy_mps, m.current_velocity.vz_mps,
            m.heading_deg, m.cable_remaining_m, m.battery_percent,
            up.RobotErrorCode.Name(m.error_code), m.error_message,
            int(g.gps_enabled), int(g.gps_fix_valid), g.latitude_deg, g.longitude_deg, g.altitude_m,
            up.NavigationStatus.Name(m.navigation_status),
            up.CableDispenseStatus.Name(m.cable_dispense_status),
            m.active_path_id, m.current_waypoint_id,
            m.loaded_path_id, m.loaded_waypoint_count, int(g.gps_ever_fixed), "%.1f" % g.gps_fix_age_s,
            m.downlink_received, m.downlink_missing,
            m.last_command.command if m.HasField("last_command") else "",
            int(m.last_command.accepted) if m.HasField("last_command") else "",
        ])
        self.rows += 1
