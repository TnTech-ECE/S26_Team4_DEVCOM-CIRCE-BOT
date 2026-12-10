#!/usr/bin/env python3
r"""
circesoft_comm.py - runs the user interface and communication for CirceBot.

This program uses the terminal to show telemetry data from CirceBot.
The program updates the terminal once per second and shows latency, RTT, and packet loss stats.
Sends a message to the robot --hz times a second (default is 20 Hz and specs are >= 10).
Between commands it is an empty heartbeat.
Commands are typed: goto or path (to load waypoints), start (starts navigation), stop (halts robot)
Commands are typed by user in terminal using circesoft_keyboard.py
e.g.  goto x y  ; path x1 y1 x2 y2  ; start  ; stop  ; help  ;
(x and y are integer values of waypoints)
--values circesoft_values can run simulated script for testing

To run program in terminal:
    python circesoft_comm.py --host 0.0.0.0 --port 8000
    python circesoft_comm.py --log-file telemetry_log.csv --save-file ..\backend\current_values.json
    python circesoft_comm.py --plain        # old one-line log instead of the dashboard (type commands + Enter)
    python circesoft_comm.py --no-color     # dashboard without ANSI colors
    python circesoft_comm.py --values circesoft_values   # scripted scenario instead of typed commands
"""
import argparse
import asyncio
import atexit
import collections
import csv
import importlib
import logging
import math
import os
import shutil
import sys
import threading
import time

import websockets

try:  # generated next to this file:  protoc --python_out=. -I ../proto ../proto/*.proto
    import CirceBot2CirceSoft_pb2 as up
    import CirceSoft2CirceBot_pb2 as down
except ImportError:  # or from the built circe_comm package (colcon build, then source install/setup.bash)
    from circe_comm.pb import down, up
from circesoft_storage import TelemetrySaver

log = logging.getLogger("circesoft_comm")


class Stats:
    def __init__(self):
        self.reset()
        self.last = None  # last telemetry message
        self.last_seq = None  # last telemetry sequence number (kept across reset())
        self.total_rx = 0     # cumulative (not cleared by reset)
        self.total_gaps = 0     # number of times the sequence jumped
        self.total_missing = 0  # number of telemetry messages that never arrived
        self.rtt_window = collections.deque(maxlen=2000)   # latest round-trip times, for max / p99
        self.rtt_max = 0.0
        self.peer = "?"
        #self.cable_start = 0.0  # largest cable value seen, for the cable bar
        self.connected_at = time.monotonic()
        self.send_lock=asyncio.Lock() # prevent sending message at same time
        # cumulative latency stats over time
        self.total_lat_sum =0.0
        self.total_lat_n=0
        self.last_rx = None     # monotonic time of the last message from CirceBot (None = nothing yet)
        self.iv_rtts = []       # RTTs since the last --stats-file row (emptied by IntervalLogger)
        # CirceBot's downlink counters (downlink_received / downlink_missing) count from when the robot
        # started, across reconnects.  Their values in the first telemetry of this connection are the
        # starting point for this connection's --stats-file rows.
        self.dl_first = None
    
    def reset(self):
        self.count, self.gaps = 0, 0
        self.lat_sum, self.lat_n, self.t0 = 0.0, 0, time.monotonic()


async def recv_loop(ws, st, source, saver):
    async for raw in ws:
        if isinstance(raw, str):
            log.warning("Ignoring TEXT frame (expected binary protobuf): %r", raw[:60])
            continue
        m = up.CirceBot2CirceSoft()
        try:
            m.ParseFromString(raw)
        except Exception as e:
            log.error("Failed to parse telemetry (%d bytes): %s", len(raw), e)
            continue
        st.last_rx = time.monotonic()
        if st.dl_first is None:
            st.dl_first = (m.downlink_received, m.downlink_missing)
        st.count += 1
        st.total_rx += 1
        if st.last_seq is not None and m.sequence_number > st.last_seq + 1:
            missing = m.sequence_number - st.last_seq - 1
            st.gaps += 1
            st.total_gaps += 1
            st.total_missing += missing
            log.warning("Telemetry sequence gap: expected %d got %d (%d missing)",
                        st.last_seq + 1, m.sequence_number, missing)
        st.last_seq = m.sequence_number
        #latency_ms = time.time() * 1000 - m.timestamp_unix_ms
        # Send an acknowledgment back to CirceBot.
        ack = down.CirceSoft2CirceBot()
        ack.is_telemetry_ack = True
        ack.ack_telemetry_sequence = m.sequence_number

        async with st.send_lock:
            await ws.send(ack.SerializeToString())

        # RTT measured by CirceBot
        rtt_ms = m.round_trip_time_ms

        if rtt_ms > 0:
            # Average RTT for the current reporting interval
            st.lat_sum += rtt_ms
            st.lat_n += 1

            # Cumulative RTT for average one-way latency
            st.total_lat_sum += rtt_ms
            st.total_lat_n += 1
            st.rtt_window.append(rtt_ms)
            st.iv_rtts.append(rtt_ms)
            st.rtt_max = max(st.rtt_max, rtt_ms)

        # Always process valid telemetry, even when RTT is zero
        st.last = m
        # A problem while saving / handling telemetry must never drop the link.
        try:
            saver.on_telemetry(m, rtt_ms)
            source.on_telemetry(m)
        except Exception:
            log.exception("Error while saving or handling telemetry (link kept up)")

async def send_loop(ws, st, hz, source, saver):
    period = 1.0 / hz
    seq = 0
    nxt = time.monotonic()
    while True:
        msg = down.CirceSoft2CirceBot()
        msg.sequence_number = seq
        msg.timestamp_unix_ms = int(time.time() * 1000)
        desc = source.next_command(msg)  # values module fills the command
        saver.note_command(msg)
        if desc:
            log.info("TX [%s]", desc)
        #await ws.send(msg.SerializeToString())
        async with st.send_lock:
            await ws.send(msg.SerializeToString())
        seq += 1
        nxt += period
        await asyncio.sleep(max(0.0, nxt - time.monotonic()))


async def watchdog_loop(st, silence_s):
    """
    Drop the connection when CirceBot has gone quiet.

    An unplugged cable does not close a TCP socket, so without this the server believes the
    link is up until the keepalive pings time out.
    """
    while True:
        await asyncio.sleep(0.5)
        if st.last_rx is not None:
            quiet = time.monotonic() - st.last_rx
            if quiet > silence_s:
                raise ConnectionError("Connection lost: nothing from CirceBot for %.1f s" % quiet)


class IntervalLogger:
    """
    Append one CSV row every --stats-interval seconds with the link's latency and loss.

    Spans reconnects, and still writes a row (link_up=0, loss 100 %) while CirceBot is away, so a
    cable pull shows up in the graph instead of leaving a hole.  Loss counts telemetry sequence
    numbers that never arrived (uplink) and the robot's own downlink counters (from telemetry).
    """

    COLUMNS = ["time_iso", "unix_s", "link_up", "rx_msgs", "uplink_missing", "uplink_loss_pct",
               "rtt_avg_ms", "rtt_p99_ms", "rtt_max_ms", "oneway_avg_ms",
               "downlink_rx", "downlink_missing", "downlink_loss_pct"]

    def __init__(self, path, interval_s, holder, hz):
        self.path, self.interval, self.holder, self.hz = path, interval_s, holder, hz
        # (stats object, rx, missing, dl_rx, dl_missing) at the last row; dl_* None = not known yet
        self.base = (None, 0, 0, None, None)

    def _row(self):
        now = time.time()
        st = self.holder.get("st")
        up_now = st is not None and st.last_rx is not None and time.monotonic() - st.last_rx < 2.0
        if st is not None and self.base[0] is st:
            _, b_rx, b_miss, b_dlrx, b_dlmiss = self.base
        else:
            # New connection: its own message counters start at 0, but CirceBot's downlink counters
            # keep counting across reconnects, so they start from this connection's first telemetry.
            b_rx, b_miss, b_dlrx, b_dlmiss = 0, 0, None, None
        rx = (st.total_rx - b_rx) if st else 0
        miss = (st.total_missing - b_miss) if st else 0
        rtts, dl_rx, dl_miss = [], 0, 0
        if st is not None:
            rtts, st.iv_rtts = st.iv_rtts, []
            m = st.last
            if m is not None:
                if b_dlrx is None:
                    b_dlrx, b_dlmiss = st.dl_first
                dl_rx, dl_miss = m.downlink_received - b_dlrx, m.downlink_missing - b_dlmiss
                b_dlrx, b_dlmiss = m.downlink_received, m.downlink_missing
            self.base = (st, st.total_rx, st.total_missing, b_dlrx, b_dlmiss)
        else:
            self.base = (None, 0, 0, None, None)
        if not up_now and rx == 0:
            loss, dl_loss = 100.0, 100.0           # nothing came in this interval
        else:
            loss = 100.0 * miss / (rx + miss) if rx + miss else 0.0
            dl_loss = 100.0 * dl_miss / (dl_rx + dl_miss) if dl_rx + dl_miss else 0.0
        f = lambda v: "%.3f" % v if v is not None else ""
        avg = sum(rtts) / len(rtts) if rtts else None
        return [time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)), "%.0f" % now, int(up_now), rx, miss,
                "%.3f" % loss, f(avg), f(percentile(rtts, 99)), f(max(rtts) if rtts else None),
                f(avg / 2.0 if avg is not None else None), dl_rx, dl_miss, "%.3f" % dl_loss]

    async def run(self):
        new = not os.path.exists(self.path) or os.path.getsize(self.path) == 0
        with open(self.path, "a", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            if new:
                w.writerow(self.COLUMNS)
                fh.flush()
            while True:
                await asyncio.sleep(self.interval)
                w.writerow(self._row())
                fh.flush()      # so the file can be opened/graphed while the test is still running


# ---- terminal dashboard -----------------------------------------------------
RESET, BOLD, DIM = "\x1b[0m", "\x1b[1m", "\x1b[2m"
RED, GREEN, YELLOW, CYAN = "\x1b[31m", "\x1b[32m", "\x1b[33m", "\x1b[36m"
USE_COLOR = True
WIDTH = 78


def paint(text, *codes):
    return ("".join(codes) + str(text) + RESET) if USE_COLOR and codes else str(text)


def bar(pct, width=24):
    pct = max(0.0, min(100.0, pct))
    n = round(width * pct / 100.0)
    col = GREEN if pct >= 50 else YELLOW if pct >= 20 else RED
    return paint("\u2588" * n, col) + paint("\u2591" * (width - n), DIM)


def badge(ok, text_ok="OK", text_bad="CHECK"):
    return paint("\u25cf " + text_ok, GREEN) if ok else paint("\u25cf " + text_bad, YELLOW)


class EventLog(logging.Handler):
    """Captures log records so they show in the dashboard instead of scrolling it."""

    def __init__(self, maxlen=8):
        super().__init__(level=logging.INFO)
        self.events = collections.deque(maxlen=maxlen)

    def emit(self, record):
        col = RED if record.levelno >= logging.ERROR else YELLOW if record.levelno >= logging.WARNING else None
        stamp = time.strftime("%H:%M:%S", time.localtime(record.created))
        line = "%s %s" % (stamp, record.getMessage())
        self.events.append(paint(line[:WIDTH - 2], col) if col else line[:WIDTH - 2])


MAX_ERROR_LINES = 4   # active errors listed under HEALTH; the rest are counted


def clip(text, width=WIDTH - 2):
    """Shorten text to fit the dashboard width (before it is painted)."""
    return text if len(text) <= width else text[:width - 3] + "..."


def mmss(seconds):
    s = int(round(max(0.0, seconds)))
    return "%d:%02d" % (s // 60, s % 60)


def percentile(values, pct):
    """pct-th percentile (nearest rank) of a list of numbers, or None if it is empty."""
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[min(len(ordered) - 1, max(0, math.ceil(pct / 100.0 * len(ordered)) - 1))]


def render_dashboard(st, events, hz_target, saver=None, console=None):
    rule = paint("─" * WIDTH, DIM)
    m = st.last
    up_s = int(time.monotonic() - st.connected_at)
    uptime = "%02d:%02d:%02d" % (up_s // 3600, up_s % 3600 // 60, up_s % 60)
    dt = max(time.monotonic() - st.t0, 1e-6)
    rate = st.count / dt
    # Average RTT over the current reporting interval
    rtt = st.lat_sum / st.lat_n if st.lat_n else None

    # Cumulative average one-way latency (RTT / 2)
    avg_latency = (
        st.total_lat_sum / st.total_lat_n / 2.0
        if st.total_lat_n else None
    )

    loss = 100.0 * st.total_missing / (st.total_rx + st.total_missing) if st.total_rx else 0.0
    p99 = percentile(st.rtt_window, 99)

    L = []
    quiet = time.monotonic() - st.last_rx if st.last_rx is not None else 0.0
    if quiet > 1.5:   # the socket can look open for a long time after the cable is pulled
        state = paint("● DISCONNECTED %.0fs" % quiet, BOLD, RED)
    else:
        state = paint("● CONNECTED", GREEN)
    L.append(paint(" CIRCESOFT", BOLD, CYAN) + paint("  USER MONITORING AND INPUT", DIM) +
             "      " + state + "  %s  up %s" % (st.peer, uptime))
    L.append(rule)

    # link health, colored against the spec limits (>=10 Hz, <20 ms, <1 % loss)
    # Link health
    rate_s = "%.1f Hz" % rate
    rtt_s = "%.2f ms" % rtt if rtt is not None else "--"
    avg_lat_s = "%.2f ms" % avg_latency if avg_latency is not None else "--"

    L.append(" LINK      RX %s    RTT %s" % (
        paint(rate_s, GREEN if rate >= hz_target * 0.95 else YELLOW),
        paint(rtt_s, GREEN if rtt is not None and rtt < 20 else YELLOW)
    ))

    L.append(" AVG ONE-WAY LATENCY %s   RTT p99 %s  max %s" % (
        paint(avg_lat_s, GREEN if avg_latency is not None and avg_latency < 10 else YELLOW),
        paint("%.1f ms" % p99, GREEN if p99 < 20 else YELLOW) if p99 is not None else "--",
        "%.1f ms" % st.rtt_max if st.total_lat_n else "--",
    ))

    L.append(" LOSS      uplink missing %d (%.2f%%) %s" % (
        st.total_missing, loss, badge(loss < 1.0, "<1%", ">=1%")
    ))
    if m is not None:
        dl_total = m.downlink_received + m.downlink_missing
        dl_loss = 100.0 * m.downlink_missing / dl_total if dl_total else 0.0
        L.append("           downlink rx %d  missing %d (%.2f%%) %s" % (
            m.downlink_received, m.downlink_missing, dl_loss, badge(dl_loss < 1.0, "<1%", ">=1%")))
    if saver is not None:
        L.append(" SAVING    " + paint(saver.summary(), DIM))
    L.append(rule)

    if m is None:
        L.append(paint(" Waiting for telemetry response from CirceBot ...", DIM))
    else:
        v = m.current_velocity
        L.append(" POSITION  x %7.2f m   y %7.2f m   z %7.2f m      HEADING %5.0f°" % (
            m.current_position.x_m, m.current_position.y_m, m.current_position.z_m, m.heading_deg))
        L.append(" VELOCITY  vx%7.2f      vy%7.2f      vz%7.2f  m/s   SPEED %4.2f m/s" % (
            v.vx_mps, v.vy_mps, v.vz_mps, math.hypot(v.vx_mps, v.vy_mps)))
        L.append(rule)
        # "no data" (not 0) when the robot has no fresh reading
        if m.battery_valid:
            L.append(" BATTERY   %s %5.1f%%  %4.1f V" % (
                bar(m.battery_percent), m.battery_percent, m.battery_voltage_v))
        else:
            L.append(" BATTERY   " + paint("no data", DIM))

        # Cable capacity is always 100 meters.
        MAX_CABLE_LENGTH_M = 100.0
        if m.cable_valid:
            cable_percentage = 100.0 * m.cable_remaining_m / MAX_CABLE_LENGTH_M
            L.append(" CABLE     %s %5.1f m left" % (
                bar(cable_percentage),
                m.cable_remaining_m
            ))
        else:
            L.append(" CABLE     " + paint("no data", DIM))
        L.append(rule)

        nav = up.NavigationStatus.Name(m.navigation_status).replace("NAVIGATION_", "")
        nav_col = {"FOLLOWING_PATH": CYAN, "MOVING_TO_WAYPOINT": CYAN, "READY": GREEN,
                   "DESTINATION_REACHED": GREEN, "FAILED": RED}.get(nav, YELLOW)
        cab = up.CableDispenseStatus.Name(m.cable_dispense_status).replace("CABLE_", "")
        cab_col = RED if "FAULT" in cab else GREEN if cab == "DISPENSING" else None
        L.append(" NAV       %s CABLE   %s" % (paint(nav.ljust(22), BOLD, nav_col),
                                               paint(cab, BOLD, cab_col) if cab_col else cab))
        p = m.nav_progress
        if nav in ("FOLLOWING_PATH", "MOVING_TO_WAYPOINT"):
            L.append(" PATH      id %-4d  reached wp %-4d  next wp %-4d (%d to go)" % (
                m.active_path_id, m.current_waypoint_id, p.target_waypoint_id, p.waypoints_remaining))
            L.append(" PROGRESS  %.1f m left   ETA %s   driving %s   recoveries %d" % (
                p.distance_remaining_m, mmss(p.eta_s) if p.eta_s > 0 else "--",
                mmss(p.navigation_time_s), p.recoveries))
        elif nav == "READY":
            L.append(" LOADED    %s, %d waypoint(s)  -  type " % (
                "path %d" % m.loaded_path_id if m.loaded_path_id else "single waypoint",
                m.loaded_waypoint_count) + paint("start", BOLD, GREEN) + " to go")
        else:
            L.append(" PATH      id %-4d  waypoint %-4d" % (m.active_path_id, m.current_waypoint_id))
            if p.failure_reason and nav in ("FAILED", "STOPPED"):
                L.append(" REASON    " + paint(clip(p.failure_reason, WIDTH - 12),
                                               RED if nav == "FAILED" else YELLOW))
        if m.HasField("last_command"):
            c = m.last_command
            L.append(" LAST CMD  %s" % (paint("%s accepted" % c.command, GREEN) if c.accepted else
                                        paint(clip("%s REFUSED: %s" % (c.command, c.reason), WIDTH - 12), BOLD, RED)))
        g = m.gps_status
        last_known = ("  last known %.5f, %.5f (%s ago)" % (g.latitude_deg, g.longitude_deg, mmss(g.gps_fix_age_s))
                      ) if g.gps_ever_fixed else ""
        if not g.gps_enabled:
            L.append(" GPS       " + paint("● OFF (switched off for this run)", DIM) + clip(last_known, 36))
        else:
            fix = g.gps_enabled and g.gps_fix_valid
            if fix or not g.gps_ever_fixed:
                L.append(" GPS       %s  %.5f, %.5f  alt %.1f m" % (
                    paint("● FIX", GREEN) if fix else paint("● NO FIX", RED),
                    g.latitude_deg, g.longitude_deg, g.altitude_m))
            else:
                L.append(" GPS       %s%s" % (paint("● NO FIX", RED), last_known))
        if m.error_code == up.ERROR_NONE:
            L.append(" STATUS    " + paint("● No errors", GREEN))
        else:
            L.append(" STATUS    " + paint(clip("● %s: %s" % (
                up.RobotErrorCode.Name(m.error_code), m.error_message or "(no message)"), WIDTH - 12), BOLD, RED))
        if m.estop_active:
            L.append(" E-STOP    " + paint("● ENGAGED", BOLD, RED))

        # every warning and error the robot's health monitor reports, worst first
        level = up.DiagnosticLevel.Name(m.diagnostics_level).replace("DIAG_", "")
        level_col = {"OK": GREEN, "WARN": YELLOW, "ERROR": RED}.get(level, DIM)
        n = len(m.active_errors)
        L.append(" HEALTH    %s  %s" % (paint("● " + level, level_col),
                                         "%d active" % n if n else "no warnings or errors"))
        for e in m.active_errors[:MAX_ERROR_LINES]:
            text = "[0x%02X] %s  %s: %s" % (e.code, e.name, e.source, e.message)
            L.append("   " + paint(clip(text, WIDTH - 4), RED if e.severity >= up.DIAG_ERROR else YELLOW))
        if n > MAX_ERROR_LINES:
            L.append(paint("   ... and %d more" % (n - MAX_ERROR_LINES), DIM))

    L.append(rule)
    L.append(paint(" EVENTS", DIM))
    # as many event lines as the terminal has room for (3..8)
    footer = 3 if console is not None else 0
    rows = shutil.get_terminal_size((WIDTH, 40)).lines
    n_events = max(3, min(8, rows - len(L) - footer - 1))
    ev = list(events)[-n_events:]
    for line in ev:
        L.append("  " + line)
    for _ in range(n_events - len(ev)):
        L.append("")
    if console is not None:
        L.append(rule)
        L.append(paint(" COMMANDS  " + console.help, DIM))
        L.append(console.prompt_line())
    return L


async def report_loop(st, events=None, hz_target=10.0, saver=None, console=None):
    while True:
        await asyncio.sleep(1.0)
        if events is not None:  # dashboard mode
            #if st.last is not None:
                #st.cable_start = max(st.cable_start, st.last.cable_remaining_m)
            lines = render_dashboard(st, events.events, hz_target, saver, console)
            if console is None:
                out = "\x1b[H" + "".join(l + "\x1b[K\n" for l in lines) + "\x1b[J"
            else:  # no newline after the prompt, so the cursor stays where the operator types
                out = "\x1b[H" + "".join(l + "\x1b[K\n" for l in lines[:-1]) + lines[-1] + "\x1b[K\x1b[J"
            sys.stdout.write(out)
            sys.stdout.flush()
            st.reset()
            continue
        dt = time.monotonic() - st.t0
        m = st.last
        if m is None:
            log.info("RX: waiting for telemetry from CirceBot ...")
        else:
            rtt = st.lat_sum / st.lat_n if st.lat_n else float("nan")

            avg_latency = (
                st.total_lat_sum / st.total_lat_n / 2.0
                if st.total_lat_n else float("nan")
            )

            log.info(
                "RX %4.1f msg/s missing=%d RTT~%.2fms AVG_LATENCY~%.2fms | pos=(%.2f,%.2f,%.2f) v=(%.2f,%.2f) hdg=%.0f "
                "batt=%s cable=%s nav=%s cabl=%s gps=%s/%s(%.5f,%.5f) path=%d wp=%d err=%s%s",
                st.count / dt, st.total_missing, rtt, avg_latency,
                m.current_position.x_m, m.current_position.y_m, m.current_position.z_m,
                m.current_velocity.vx_mps, m.current_velocity.vy_mps, m.heading_deg,
                "%.1f%%" % m.battery_percent if m.battery_valid else "--",
                "%.1fm" % m.cable_remaining_m if m.cable_valid else "--",
                up.NavigationStatus.Name(m.navigation_status),
                up.CableDispenseStatus.Name(m.cable_dispense_status),
                "en" if m.gps_status.gps_enabled else "off",
                "fix" if m.gps_status.gps_fix_valid else "nofix",
                m.gps_status.latitude_deg, m.gps_status.longitude_deg,
                m.active_path_id, m.current_waypoint_id,
                up.RobotErrorCode.Name(m.error_code) + (f" '{m.error_message}'" if m.error_message else ""),
                " active=[%s]" % ",".join("0x%02X" % e.code for e in m.active_errors) if m.active_errors else "",
            )
        st.reset()


# ---- typed commands -----------------------------------------------------------
class PromptLine:
    """The command being typed on the dashboard's "> " line, one key at a time."""

    def __init__(self, maxlen=WIDTH - 4):
        self.text = ""
        self.maxlen = maxlen
        self._esc = 0    # inside an escape sequence (arrow keys etc. on Linux)
        self._skip = 0   # Windows: a special key is two characters, skip the second

    def feed(self, ch):
        """Add one key.  Returns the finished line when Enter is pressed, else None."""
        if self._skip:
            self._skip -= 1
            return None
        if ch in ("\x00", "\xe0"):          # Windows arrow / function key: a code follows
            self._skip = 1
            return None
        if self._esc == 1:
            if ch in "[O":                  # ESC [ ... : an arrow / function key
                self._esc = 2
                return None
            self._esc = 0
            self.text = ""                  # a lone Esc clears the line
        elif self._esc == 2:
            if "\x40" <= ch <= "\x7e":      # the last character of the sequence
                self._esc = 0
            return None
        if ch == "\x1b":
            self._esc = 1
        elif ch in ("\r", "\n"):
            line, self.text = self.text, ""
            return line
        elif ch in ("\x7f", "\x08"):        # Backspace
            self.text = self.text[:-1]
        elif ch == "\x15":                  # Ctrl-U clears the line
            self.text = ""
        elif ch.isprintable() and len(self.text) < self.maxlen:
            self.text += ch
        return None


class Console:
    """Typed commands, passed to the command source of the live connection."""

    def __init__(self, help_text, dashboard):
        self.help = help_text
        self.dashboard = dashboard
        self.prompt = PromptLine()
        self.source = None   # set while CirceBot is connected
        self.on_quit = None  # called (in the asyncio thread) when Ctrl-C is typed

    def prompt_line(self):
        return paint(" > ", BOLD, CYAN) + self.prompt.text

    def on_key(self, ch):
        if ch == "\x03":    # Ctrl-C.  Windows' msvcrt.getwch() hands it over as a key instead of
            if self.on_quit:   # raising KeyboardInterrupt, so it has to be handled here.
                self.on_quit()
            return
        line = self.prompt.feed(ch)
        if line is not None:
            self.submit(line)
        if self.dashboard:  # redraw just the prompt now; the rest refreshes once a second
            sys.stdout.write("\r" + self.prompt_line() + "\x1b[K")
            sys.stdout.flush()

    def submit(self, line):
        if not line.strip():
            return
        handler = getattr(self.source, "on_operator_line", None)
        if handler is None:
            log.warning("Not connected to CirceBot: %r not sent", line.strip())
            return
        handler(line)

    def start(self, loop):
        """Read the keyboard in a background thread; keys (or lines) are handled in the asyncio thread."""
        if self.dashboard and os.name == "nt":
            import msvcrt

            def read():
                return msvcrt.getwch()
        elif self.dashboard and sys.stdin is not None and sys.stdin.isatty():
            import termios
            import tty
            fd = sys.stdin.fileno()
            saved = termios.tcgetattr(fd)
            tty.setcbreak(fd)  # keys arrive one at a time without echo; Ctrl-C still works
            atexit.register(termios.tcsetattr, fd, termios.TCSADRAIN, saved)

            def read():
                data = os.read(fd, 64)
                if not data:
                    raise EOFError
                return data.decode("utf-8", "ignore")
        else:  # --plain, or input piped in: whole lines
            def lines():
                for line in sys.stdin:
                    loop.call_soon_threadsafe(self.submit, line)
            if sys.stdin is not None:
                threading.Thread(target=lines, daemon=True, name="keyboard").start()
            return

        def keys():
            try:
                while True:
                    for ch in read():
                        loop.call_soon_threadsafe(self.on_key, ch)
            except (EOFError, OSError):
                pass
        threading.Thread(target=keys, daemon=True, name="keyboard").start()


def make_handler(args, create_source, events=None, saver=None, console=None, holder=None):
    async def handler(ws):
        peer = getattr(ws, "remote_address", "?")
        path = getattr(getattr(ws, "request", None), "path", None) or getattr(ws, "path", "?")
        log.info("CirceBot connected from %s (path %s)", peer, path)
        if events is not None:
            sys.stdout.write("\x1b[2J")  # clear the "waiting" text; dashboard takes over
        st = Stats()
        st.peer = str(peer[0]) if isinstance(peer, tuple) else str(peer)
        if holder is not None:
            holder["st"] = st
        source = create_source()  # fresh command source per connection
        source.start()
        if console is not None:
            console.source = source  # typed commands now go to this connection
        tasks = [asyncio.create_task(recv_loop(ws, st, source, saver)),
                 asyncio.create_task(send_loop(ws, st, args.hz, source, saver)),
                 asyncio.create_task(report_loop(st, events, args.hz, saver, console)),
                 asyncio.create_task(watchdog_loop(st, args.silence))]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for t in done:  # make a crashed task visible instead of silently closing the link
                if not t.cancelled() and t.exception() is not None:
                    log.error("Connection task failed: %r", t.exception())
        finally:
            for t in tasks:
                t.cancel()
            if console is not None and console.source is source:
                console.source = None
            if holder is not None and holder.get("st") is st:
                holder["st"] = None
            log.warning("CirceBot disconnected (%s) - waiting for it to reconnect", peer)
            if events is not None:  # the last dashboard frame would otherwise stay on screen saying CONNECTED
                sys.stdout.write("\x1b[2J\x1b[H" + paint(" LINK DOWN - waiting for CirceBot ...", BOLD, RED) + "\n\n" +
                                 "\n".join("  " + e for e in events.events) + "\n")
                sys.stdout.flush()
    return handler


async def main(args, create_source, events=None, console=None):
    saver = TelemetrySaver(args.save_file, args.log_file, args.save_hz)
    log.info("Saving telemetry: %s", saver.summary())
    holder = {"st": None}
    stats_task = None
    if args.stats_file:
        stats_task = asyncio.create_task(IntervalLogger(args.stats_file, args.stats_interval, holder, args.hz).run())
        log.info("Link stats every %g s -> %s", args.stats_interval, args.stats_file)
    quit_event = asyncio.Event()
    if console is not None:
        console.on_quit = quit_event.set
        console.start(asyncio.get_running_loop())
    try:
        async with websockets.serve(make_handler(args, create_source, events, saver, console, holder),
                                    args.host, args.port, max_size=2**20, close_timeout=1):
            msg = "CirceSoft listening on ws://%s:%d (any path, e.g. /ws) - waiting for CirceBot ..." % (
                args.host, args.port)
            log.info(msg)
            if events is not None:  # dashboard mode hides log lines until CirceBot connects
                print(msg, flush=True)
            await quit_event.wait()     # Ctrl-C (typed or signalled) ends this
    finally:
        if stats_task is not None:
            stats_task.cancel()
        saver.close()


if __name__ == "__main__":
    # Pre-parse --values so the chosen module can add its own CLI flags.
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--values", default="circesoft_keyboard",
                     help="module providing add_arguments(parser) and create(args); "
                          "circesoft_keyboard = typed commands, circesoft_values = scripted scenario")
    known, _ = pre.parse_known_args()
    values = importlib.import_module(known.values)

    ap = argparse.ArgumentParser(description="CirceSoft WebSocket server (command sender / telemetry receiver)",
                                 parents=[pre])
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--hz", type=float, default=20.0, help="message rate to the robot (spec: >=10)")
    ap.add_argument("--save-file", default="current_values.json",
                    help="JSON file holding the latest telemetry (original CirceSoft keys); '' disables")
    ap.add_argument("--save-hz", type=float, default=5.0, help="how often --save-file is rewritten")
    ap.add_argument("--log-file", default="", help="CSV with one row per telemetry message (off by default)")
    ap.add_argument("--stats-file", default="link_stats.csv",
                    help="CSV with one latency / packet-loss row per --stats-interval; '' disables")
    ap.add_argument("--stats-interval", type=float, default=60.0, help="seconds between --stats-file rows")
    ap.add_argument("--silence", type=float, default=3.0,
                    help="treat the link as down after this many seconds without a message from CirceBot")
    ap.add_argument("--plain", action="store_true", help="scrolling one-line log instead of the dashboard")
    ap.add_argument("--no-color", action="store_true", help="dashboard without ANSI colors")
    values.add_arguments(ap)
    a = ap.parse_args()

    dashboard = sys.stdout.isatty() and not a.plain
    USE_COLOR = not a.no_color and "NO_COLOR" not in os.environ
    events = None
    if dashboard:
        if os.name == "nt":
            os.system("")  # enables ANSI escape handling in Windows 10+ terminals
        try:
            sys.stdout.reconfigure(encoding="utf-8")  # box / bar characters
        except Exception:
            pass
        events = EventLog()
        logging.basicConfig(level=logging.INFO, handlers=[events])
    else:
        logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s", datefmt="%H:%M:%S")
    # Typed commands, if the values module takes them (circesoft_keyboard does; the scenario does not).
    help_text = getattr(values, "HELP", None)
    console = Console(help_text, dashboard) if help_text else None
    try:
        asyncio.run(main(a, lambda: values.create(a), events, console))
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\x1b[0m\n")
        sys.stdout.flush()
