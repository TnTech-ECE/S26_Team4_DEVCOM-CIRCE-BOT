#!/usr/bin/env python3
"""
circebot_comm.py - runs the communication part of CirceBot (the robot end of the link).

The robot-side partner of circesoft_comm.py.  CirceSoft runs the WebSocket server; this connects to it,
sends telemetry --hz times a second, and passes the commands it receives to the values module.
It owns the WebSocket, sequence numbers, timestamps and RTT.  The values module owns the data:

    ros2 run circe_comm circebot_comm.py --url ws://<laptop>:8000/ws                    # the real robot
    ros2 run circe_comm circebot_comm.py --values circebot_values --url ws://...        # RobotSim, if present

A values module provides add_arguments(ap) and create(args).  create() returns the robot object:
    handle_command(msg)   a CirceSoft2CirceBot that carries a command
    update(dt)            called before every telemetry message (the simulator steps here)
    fill_telemetry(m)     fill a CirceBot2CirceSoft; sequence number, timestamp and RTT are set here
    summary()             one line for the log
    link_alive()          optional: called for every message CirceSoft sends, acks included
    close()               optional: called on the way out

Protocol (as circesoft_comm.py expects it):
  * one binary CirceBot2CirceSoft per period, sequence_number counting up by one;
  * CirceSoft answers each with is_telemetry_ack set and ack_telemetry_sequence = that number.
    The time between the two is the round-trip time, reported back in round_trip_time_ms;
  * CirceSoft sends a CirceSoft2CirceBot message at the command rate (spec: >= 10 Hz); between commands it
    is an empty heartbeat.  The robot counts gaps in its sequence numbers (downlink_missing in telemetry).

The link reconnects by itself: if CirceSoft is not up yet, after it restarts, and after --silence seconds
without hearing anything (a dead Wi-Fi link can leave the socket open).
"""
import argparse
import asyncio
import importlib
import logging
import signal
import sys
import time

import websockets

from circe_comm.pb import up    # uplink:   CirceBot  -> CirceSoft
from circe_comm.pb import down  # downlink: CirceSoft -> CirceBot

log = logging.getLogger("circebot_comm")

BACKOFF_FIRST_S = 0.5
BACKOFF_MAX_S = 5.0
SENT_KEPT = 400  # send times kept for matching acks


class Stats:
    def __init__(self):
        self.reset()
        self.seq = 0             # next telemetry sequence number (kept across reconnects)
        self.sent_at = {}        # sequence number -> monotonic send time, until acked
        self.rtt_ms = 0.0        # latest round-trip time, sent back to CirceSoft
        self.connected = False
        self.connects = 0
        self.last_rx = None      # monotonic time CirceSoft was last heard on this connection
        self.total_tx = 0
        self.dl_rx = 0           # command-stream messages received (acks are not counted)
        self.dl_missing = 0      # command-stream sequence numbers that never arrived
        self.dl_last = None      # last command-stream sequence number on THIS connection
        self.fill_errors = 0
        self.send_lock = asyncio.Lock()

    def reset(self):
        self.count, self.acks, self.commands = 0, 0, 0
        self.rtt_sum, self.rtt_n, self.t0 = 0.0, 0, time.monotonic()


async def send_loop(ws, st, hz, robot, silence_s):
    period = 1.0 / hz
    last = nxt = time.monotonic()
    while True:
        now = time.monotonic()
        if now - st.last_rx > silence_s:
            raise ConnectionError("nothing received from CirceSoft for %.0f s" % (now - st.last_rx))
        robot.update(now - last)
        last = now
        m = up.CirceBot2CirceSoft()
        try:
            robot.fill_telemetry(m)
        except Exception:
            st.fill_errors += 1
            if st.fill_errors % 200 == 1:  # not 20 times a second
                log.exception("Error while filling telemetry (sending what was filled)")
        m.sequence_number = st.seq
        m.timestamp_unix_ms = int(time.time() * 1000)
        m.round_trip_time_ms = st.rtt_ms
        m.downlink_received, m.downlink_missing = st.dl_rx, st.dl_missing
        st.sent_at[st.seq] = time.monotonic()
        if len(st.sent_at) > SENT_KEPT:
            del st.sent_at[next(iter(st.sent_at))]
        async with st.send_lock:
            await ws.send(m.SerializeToString())
        st.seq += 1
        st.count += 1
        st.total_tx += 1
        nxt += period
        now = time.monotonic()
        if nxt < now - period:  # fell behind (e.g. the Pi was busy): don't send a burst to catch up
            nxt = now
        await asyncio.sleep(max(0.0, nxt - now))


async def recv_loop(ws, st, robot):
    alive = getattr(robot, "link_alive", None)
    async for raw in ws:
        if isinstance(raw, str):
            log.warning("Ignoring TEXT frame (expected binary protobuf): %r", raw[:60])
            continue
        msg = down.CirceSoft2CirceBot()
        try:
            msg.ParseFromString(raw)
        except Exception as e:
            log.error("Failed to parse a CirceSoft message (%d bytes): %s", len(raw), e)
            continue
        now = time.monotonic()
        st.last_rx = now
        if alive is not None:
            alive()
        if not msg.is_telemetry_ack:
            # CirceSoft numbers its command stream 0, 1, 2 ...; a jump is a message that never arrived.
            # (Acks carry no number of their own.)
            st.dl_rx += 1
            if st.dl_last is not None and msg.sequence_number > st.dl_last + 1:
                st.dl_missing += msg.sequence_number - st.dl_last - 1
            st.dl_last = msg.sequence_number
        if msg.is_telemetry_ack:
            st.acks += 1
            sent = st.sent_at.pop(msg.ack_telemetry_sequence, None)
            if sent is not None:
                st.rtt_ms = (now - sent) * 1000.0
                st.rtt_sum += st.rtt_ms
                st.rtt_n += 1
        if msg.WhichOneof("command") is not None:
            st.commands += 1
            # A problem with one command must never drop the link.
            try:
                robot.handle_command(msg)
            except Exception:
                log.exception("Error while handling command %s (link kept up)", msg.WhichOneof("command"))


async def report_loop(st, robot, every_s):
    while True:
        await asyncio.sleep(every_s)
        dt = max(time.monotonic() - st.t0, 1e-6)
        rtt = st.rtt_sum / st.rtt_n if st.rtt_n else float("nan")
        try:
            summary = robot.summary()
        except Exception as e:
            summary = "(summary failed: %s)" % e
        if st.connected:
            log.info("TX %4.1f msg/s acks %4.1f/s RTT~%.2fms cmds %d dl %d (missing %d) | %s",
                     st.count / dt, st.acks / dt, rtt, st.commands, st.dl_rx, st.dl_missing, summary)
        else:
            log.info("NOT CONNECTED | %s", summary)
        st.reset()


async def session(ws, st, args, robot):
    tasks = [asyncio.ensure_future(send_loop(ws, st, args.hz, robot, args.silence)),
             asyncio.ensure_future(recv_loop(ws, st, robot))]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for t in done:  # make a crashed task visible instead of silently closing the link
            if not t.cancelled() and t.exception() is not None:
                raise t.exception()
    finally:
        for t in tasks:
            t.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


async def main(args, robot, st=None):
    st = st or Stats()
    report = asyncio.ensure_future(report_loop(st, robot, args.report)) if args.report > 0 else None
    backoff = BACKOFF_FIRST_S
    try:
        while True:
            try:
                async with websockets.connect(args.url, max_size=2**20, open_timeout=5.0, close_timeout=1.0) as ws:
                    backoff = BACKOFF_FIRST_S
                    st.connects += 1
                    st.connected, st.last_rx = True, time.monotonic()
                    st.sent_at.clear()
                    st.rtt_ms = 0.0
                    st.dl_last = None
                    alive = getattr(robot, "link_alive", None)
                    if alive is not None:
                        alive()
                    log.info("Connected to CirceSoft at %s", args.url)
                    await session(ws, st, args, robot)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                if st.connected:
                    log.warning("Lost CirceSoft (%s); reconnecting", e or type(e).__name__)
                elif backoff == BACKOFF_FIRST_S:
                    log.warning("Cannot reach CirceSoft at %s (%s); retrying", args.url, e or type(e).__name__)
            else:
                log.warning("CirceSoft closed the connection; reconnecting")
            finally:
                st.connected = False
            await asyncio.sleep(backoff)
            backoff = min(backoff * 2.0, BACKOFF_MAX_S)
    finally:
        if report is not None:
            report.cancel()


def load_values(name):
    """Import a values module: from this package first (circebot_values_ros), else from the path."""
    for full in ("circe_comm." + name, name):
        try:
            return importlib.import_module(full)
        except ModuleNotFoundError as e:
            if e.name not in (full, full.rpartition(".")[0] or full):
                raise  # the module exists but something it imports is missing
    raise SystemExit("values module %r not found" % name)


def without_ros_args(argv):
    """Drop '--ros-args ... [--]' (added by ros2 launch); rclpy reads those from sys.argv itself."""
    out, skipping = [], False
    for a in argv:
        if a == "--ros-args":
            skipping = True
        elif skipping and a == "--":
            skipping = False
        elif not skipping:
            out.append(a)
    return out


if __name__ == "__main__":
    argv = without_ros_args(sys.argv[1:])
    # Pre-parse --values so the chosen module can add its own CLI flags.
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--values", default="circebot_values_ros",
                     help="module providing add_arguments(parser) and create(args)")
    known, _ = pre.parse_known_args(argv)
    values = load_values(known.values)

    ap = argparse.ArgumentParser(description="CirceBot WebSocket client (telemetry sender / command receiver)",
                                 parents=[pre])
    ap.add_argument("--url", default="ws://127.0.0.1:8000/ws", help="CirceSoft address, e.g. ws://<laptop>:8000/ws")
    ap.add_argument("--hz", type=float, default=20.0, help="telemetry rate (spec: >=10)")
    ap.add_argument("--silence", type=float, default=5.0,
                    help="reconnect after this many seconds without hearing from CirceSoft")
    ap.add_argument("--report", type=float, default=5.0, help="seconds between status lines (0 = none)")
    values.add_arguments(ap)
    a = ap.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s", datefmt="%H:%M:%S")
    robot = values.create(a)
    log.info("CirceBot link: %s at %g Hz, values from %s", a.url, a.hz, values.__name__)
    try:
        asyncio.run(main(a, robot))
    except KeyboardInterrupt:
        pass
    finally:
        # ros2 launch sends Ctrl-C twice (the terminal's and its own); finish closing either way.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        close = getattr(robot, "close", None)
        if close is not None:
            close()
        signal.signal(signal.SIGINT, signal.SIG_IGN)
