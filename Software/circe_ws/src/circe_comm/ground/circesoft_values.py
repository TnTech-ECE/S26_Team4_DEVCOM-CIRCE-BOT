#!/usr/bin/env python3
"""
circesoft_values.py - simulated CirceSoft values.

Runs fake user commands.
circesoft_comm.py runs the communication and terminal user interface.

This is only a simulation and should be replaced with actual user interaction.

"""
import logging
import time

log = logging.getLogger("circesoft_values")


# ---- command builders -------------------------------------------------------
def _gps(lat, lon, alt, valid):
    def f(m):
        g = m.gps_position
        g.latitude_deg, g.longitude_deg, g.altitude_m, g.valid = lat, lon, alt, valid
    return f


def _path(path_id, pts):
    def f(m):
        p = m.planned_path
        p.path_id = path_id
        for i, (x, y, z) in enumerate(pts, start=1):
            w = p.waypoints.add()
            w.waypoint_id, w.x_m, w.y_m, w.z_m = i, x, y, z
        p.destination_waypoint_id = len(pts)
    return f


def _next(wp_id, x, y, z=0.0):
    def f(m):
        w = m.next_position
        w.waypoint_id, w.x_m, w.y_m, w.z_m = wp_id, x, y, z
    return f


def _start(path_id=0):
    def f(m):
        m.start.path_id = path_id
    return f


def _stop(reason):
    def f(m):
        m.stop.reason = reason
    return f


# (seconds after connect, description, builder).  Edit freely.
SCENARIO = [
    (0.0,  "GPS reference (valid)",     _gps(36.0, -85.0, 300.0, True)),
    (1.0,  "Load path: 5 m square",     _path(1, [(5, 0, 0), (5, 5, 0), (0, 5, 0), (0, 0, 0)])),
    (3.0,  "START path 1",              _start(1)),   # the rover lays cable by itself once it moves
    (25.0, "Load single next_position", _next(100, 2.0, 2.0)),
    (27.0, "START",                     _start()),
    (30.0, "GPS invalid (error test)",  _gps(0.0, 0.0, 0.0, False)),
    (32.0, "GPS valid again",           _gps(36.0, -85.0, 300.0, True)),
    (36.0, "STOP",                      _stop("scenario complete")),
]


class ScenarioCommandSource:
    """
    Replays SCENARIO on a clock that starts when CirceBot connects.

    Between scripted events it sends an empty heartbeat (sequence number and timestamp only)
    so the downlink stays continuous (spec: >=10 Hz).  The scenario does not wait for the robot:
    start comes 2 s after the load, so it only works if the robot confirms that quickly.
    """

    def __init__(self, loop=False):
        self.loop = loop
        self._events = []
        self._t0 = 0.0
        self._clock = time.monotonic

    def start(self):
        self._reset_scenario()

    def _reset_scenario(self):
        self._events = list(SCENARIO)
        self._t0 = self._clock()

    def next_command(self, msg):
        elapsed = self._clock() - self._t0
        desc = None
        if self._events and self._events[0][0] <= elapsed:
            _, desc, build = self._events.pop(0)
            build(msg)
            desc = "%s (t=%.1fs)" % (desc, elapsed)

        if not self._events and self.loop:
            self._reset_scenario()
        return desc

    def on_telemetry(self, tele):
        pass  # the scripted scenario ignores telemetry


# ---- hooks used by circesoft_comm.py ----------------------------------------
def add_arguments(ap):
    ap.add_argument("--loop", action="store_true", help="repeat the scenario forever")


def create(args):
    return ScenarioCommandSource(loop=args.loop)
