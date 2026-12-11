#!/usr/bin/env python3
"""
A small stand-in for CirceSoft, for testing the robot side without the front end.

    ros2 run circe_comm ground_echo.py                 # listens on ws://0.0.0.0:8000

It acknowledges telemetry, prints what it receives as one JSON line a second, and
sends the commands you type:

    goto X Y [ID]             load one waypoint (next_position); the rover waits
    path X1 Y1 X2 Y2 ...      load a planned path; waypoint ids are 1, 2, ...
    start [PATH_ID]           drive what is loaded
    stop [REASON]
    gps LAT LON [ALT]         GPS reference;  `gps off` sends an invalid one

The rover lays cable by itself.  Like CirceSoft it sends an empty heartbeat between your
commands, so the robot always hears something. Commands can also be piped in:  (sleep 5; echo "goto 2 0") | ground_echo.py
"""

import argparse
import asyncio
import json
import sys
import threading
import time

from circe_comm.pb import down, up
from google.protobuf.json_format import MessageToDict
import websockets


def to_dict(msg):
    """Protobuf -> dict that also shows fields at their default (0, false, '')."""
    try:
        return MessageToDict(msg, preserving_proto_field_name=True,
                             always_print_fields_with_no_presence=True)
    except TypeError:       # protobuf < 5.26 names the option differently
        return MessageToDict(msg, preserving_proto_field_name=True,
                             including_default_value_fields=True)


class Ground:

    def __init__(self, hz, print_hz):
        self.period = 1.0 / hz
        self.print_period = 1.0 / print_hz if print_hz > 0 else 0.0
        self.pending = []       # (description, function that fills a command)
        self.path_id = 0
        self.last_path_id = 0
        self.waypoint_id = 100

    # ---- typed commands --------------------------------------------------------------

    def parse(self, line):
        words = line.split()
        if not words:
            return
        try:
            self.pending.append((line.strip(), self._builder(words[0].lower(), words[1:])))
        except (ValueError, IndexError) as exc:
            print(f'?? {line.strip()!r}: {exc}. Commands: goto, path, start, stop, gps',
                  file=sys.stderr, flush=True)

    def _builder(self, verb, args):
        if verb == 'goto':
            x, y = float(args[0]), float(args[1])
            if len(args) > 2:
                wp_id = int(args[2])
            else:
                self.waypoint_id += 1
                wp_id = self.waypoint_id

            self.last_path_id = 0

            def build(m):
                w = m.next_position
                w.waypoint_id, w.x_m, w.y_m = wp_id, x, y
            return build
        if verb == 'path':
            numbers = [float(a) for a in args]
            if not numbers or len(numbers) % 2:
                raise ValueError('path needs pairs of X Y')
            self.path_id += 1
            path_id = self.path_id
            self.last_path_id = path_id

            def build(m):
                m.planned_path.path_id = path_id
                for i in range(0, len(numbers), 2):
                    w = m.planned_path.waypoints.add()
                    w.waypoint_id, w.x_m, w.y_m = i // 2 + 1, numbers[i], numbers[i + 1]
                m.planned_path.destination_waypoint_id = len(numbers) // 2
            return build
        if verb == 'stop':
            reason = ' '.join(args) or 'operator stop'

            def build(m):
                m.stop.reason = reason
            return build
        if verb == 'start':
            path_id = int(args[0]) if args else self.last_path_id

            def build(m):
                m.start.path_id = path_id
            return build
        if verb == 'gps':
            valid = args[0] != 'off'
            lat, lon = (float(args[0]), float(args[1])) if valid else (0.0, 0.0)
            alt = float(args[2]) if valid and len(args) > 2 else 0.0

            def build(m):
                g = m.gps_position
                g.latitude_deg, g.longitude_deg, g.altitude_m, g.valid = lat, lon, alt, valid
            return build
        raise ValueError(f'unknown command {verb!r}')

    # ---- one robot connection --------------------------------------------------------

    async def handler(self, ws):
        print(f'# CirceBot connected from {getattr(ws, "remote_address", "?")}',
              file=sys.stderr, flush=True)
        send_lock = asyncio.Lock()
        stats = {'count': 0, 'gaps': 0, 'last_seq': None, 'last': None, 't0': time.monotonic()}

        async def receive():
            async for raw in ws:
                if isinstance(raw, str):
                    continue
                m = up.CirceBot2CirceSoft()
                m.ParseFromString(raw)
                if stats['last_seq'] is not None and m.sequence_number > stats['last_seq'] + 1:
                    stats['gaps'] += m.sequence_number - stats['last_seq'] - 1
                stats['last_seq'], stats['last'] = m.sequence_number, m
                stats['count'] += 1
                ack = down.CirceSoft2CirceBot()
                ack.is_telemetry_ack = True
                ack.ack_telemetry_sequence = m.sequence_number
                async with send_lock:
                    await ws.send(ack.SerializeToString())

        async def send():
            seq = 0
            while True:
                msg = down.CirceSoft2CirceBot()
                msg.sequence_number = seq
                msg.timestamp_unix_ms = int(time.time() * 1000)
                if self.pending:
                    text, build = self.pending.pop(0)
                    build(msg)
                    print(f'# sent: {text}', file=sys.stderr, flush=True)
                # else: an empty heartbeat (sequence number and timestamp only)
                async with send_lock:
                    await ws.send(msg.SerializeToString())
                seq += 1
                await asyncio.sleep(self.period)

        async def show():
            while self.print_period:
                await asyncio.sleep(self.print_period)
                if stats['last'] is None:
                    continue
                now = time.monotonic()
                out = to_dict(stats['last'])
                out['_link'] = {'rx_hz': round(stats['count'] / (now - stats['t0']), 1),
                                'gaps': stats['gaps']}
                stats['count'], stats['t0'] = 0, now
                print(json.dumps(out), flush=True)

        tasks = [asyncio.ensure_future(t()) for t in (receive, send, show)]
        try:
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in tasks:
                task.cancel()
            print('# CirceBot disconnected', file=sys.stderr, flush=True)


async def serve(args):
    ground = Ground(args.hz, args.print_hz)
    loop = asyncio.get_running_loop()

    def read_stdin():
        for line in sys.stdin:
            loop.call_soon_threadsafe(ground.parse, line)

    threading.Thread(target=read_stdin, daemon=True).start()
    # No `async with`: closing a server that still has a client hangs with websockets 10
    # on Python 3.12, and Ctrl-C should just exit.
    await websockets.serve(ground.handler, args.host, args.port, max_size=2 ** 20)
    print(f'# listening on ws://{args.host}:{args.port} - waiting for CirceBot ...',
          file=sys.stderr, flush=True)
    await asyncio.Future()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--hz', type=float, default=20.0, help='message rate (spec: >= 10)')
    ap.add_argument('--print-hz', type=float, default=1.0,
                    help='telemetry lines printed per second (0 = none)')
    try:
        asyncio.run(serve(ap.parse_args()))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
