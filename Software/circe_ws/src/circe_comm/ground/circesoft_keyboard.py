"""
circesoft_keyboard.py - CirceSoft commands typed by the user.

Type the following commands into CirceSoft Comm to run/control robot

    goto X Y [ID]              load one waypoint, map frame, metres       (short: g)
    path X1 Y1 X2 Y2 ...       load a path of waypoints                   (short: p)
    start [PATH_ID]            drive what is loaded                       (short: go)
    stop [REASON]              cancel navigation; CirceBot stops          (short: s)
    gps LAT LON [ALT] | gps off    send a GPS reference
    help

CirceBot saves the waypoints (NAV READY) and does not move until you type
start (or go).  The load is re-sent until the robot confirms it in its telemetry, and CirceBot will
not start until it has.  CirceBot lays cable by itself, so there is no cable command.

Map frame: metres from where the rover started, +x = the way it faced, +y = to its left.
The "stop" command takes priority over other commands.

Every message is sent at the command rate (spec: >= 10 Hz); between commands it is an empty
heartbeat carrying only the sequence number and timestamp.
"""
import logging
import math

import time

try:  # generated next to this file:  protoc --python_out=. -I ../proto ../proto/*.proto
    import CirceBot2CirceSoft_pb2 as up
except ImportError:  # or from the built circe_comm package (colcon build, then source install/setup.bash)
    from circe_comm.pb import up

log = logging.getLogger("circesoft_keyboard")

# Shown on the dashboard above the prompt.
HELP = "goto X Y | path X1 Y1 X2 Y2 .. | start | stop | gps LAT LON"

RESEND_S = 0.5     # a load the robot has not confirmed yet is sent again this often
CONFIRM_S = 5.0    # ... and given up after this long

# Kept for the whole run, not per connection: waypoint / path ids must not repeat after a reconnect.
_next_ids = {"waypoint": 100, "path": 0}


def _number(text, what):
    try:
        value = float(text)
    except ValueError:
        raise ValueError("%s must be a number, not %r" % (what, text)) from None
    if not math.isfinite(value):
        raise ValueError("%s must be a real number" % what)
    return value


def _next_id(kind):
    _next_ids[kind] += 1
    return _next_ids[kind]


def parse(words):
    """
    Turn typed words into (description, builder, info).

    The builder fills one CirceSoft2CirceBot message.  info says what the command is, for the
    load-then-start handshake:  {"kind": "load", "path_id": N, "count": K}, {"kind": "start", "path_id": N}
    or {"kind": "stop"} / {"kind": "gps"}.  Raises ValueError with a message for the operator.
    """
    verb, args = words[0].lower(), words[1:]

    if verb in ("goto", "g"):
        if len(args) not in (2, 3):
            raise ValueError("usage: goto X Y [ID]")
        x, y = _number(args[0], "X"), _number(args[1], "Y")
        if len(args) == 3:
            if not args[2].isdigit() or int(args[2]) == 0:
                raise ValueError("ID must be a positive whole number")
            wp_id = int(args[2])
        else:
            wp_id = _next_id("waypoint")

        def build(m):
            w = m.next_position
            w.waypoint_id, w.x_m, w.y_m, w.z_m = wp_id, x, y, 0.0
        # a single waypoint is not part of a path: the robot reports path id 0
        return ("load waypoint %d at (%.2f, %.2f)" % (wp_id, x, y), build,
                {"kind": "load", "path_id": 0, "count": 1})

    if verb in ("path", "p"):
        if not args or len(args) % 2:
            raise ValueError("usage: path X1 Y1 X2 Y2 ...  (pairs of numbers)")
        pts = [(_number(args[i], "X%d" % (i // 2 + 1)), _number(args[i + 1], "Y%d" % (i // 2 + 1)))
               for i in range(0, len(args), 2)]
        path_id = _next_id("path")

        def build(m):
            p = m.planned_path
            p.path_id = path_id
            for i, (x, y) in enumerate(pts, start=1):
                w = p.waypoints.add()
                w.waypoint_id, w.x_m, w.y_m, w.z_m = i, x, y, 0.0
            p.destination_waypoint_id = len(pts)
        return ("load path %d: %s" % (path_id, " -> ".join("(%g, %g)" % pt for pt in pts)), build,
                {"kind": "load", "path_id": path_id, "count": len(pts)})

    if verb in ("start", "go"):
        if len(args) > 1 or (args and not args[0].isdigit()):
            raise ValueError("usage: start [PATH_ID]")
        path_id = int(args[0]) if args else None     # None = the path loaded last

        def build(m):
            m.start.path_id = path_id or 0
        return "START", build, {"kind": "start", "path_id": path_id}

    if verb in ("stop", "s"):
        reason = " ".join(args) or "operator stop"

        def build(m):
            m.stop.reason = reason
        return "STOP (%s)" % reason, build, {"kind": "stop"}

    if verb in ("cable", "c"):
        raise ValueError("CirceBot lays cable by itself; there is no cable command")

    if verb == "gps":
        if len(args) == 1 and args[0].lower() == "off":
            lat = lon = alt = 0.0
            valid = False
        elif len(args) in (2, 3):
            lat, lon = _number(args[0], "LAT"), _number(args[1], "LON")
            alt = _number(args[2], "ALT") if len(args) == 3 else 0.0
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise ValueError("LAT must be -90..90 and LON -180..180")
            valid = True
        else:
            raise ValueError("usage: gps LAT LON [ALT] | gps off")

        def build(m):
            g = m.gps_position
            g.latitude_deg, g.longitude_deg, g.altitude_m, g.valid = lat, lon, alt, valid
        return (("GPS reference %.6f, %.6f" % (lat, lon)) if valid else "GPS reference invalid"), build, {"kind": "gps"}

    raise ValueError("unknown command %r" % words[0])


class _Upload:
    """A load the robot has not confirmed yet; it is re-sent until it does."""

    def __init__(self, desc, build, path_id, count, now):
        self.desc, self.build, self.path_id, self.count = desc, build, path_id, count
        self.t0, self.last_sent, self.first_seq = now, None, None


class KeyboardCommandSource:
    """Sends what the operator types.  Between commands, an empty heartbeat."""

    help = HELP

    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._pending = []        # (description, builder, info), oldest first
        self._upload = None       # the load being confirmed
        self._loaded_id = 0       # path id of the last load, what a plain "start" asks for
        self._have_load = False
        self._start_seq = None    # sequence number of the start that was sent, until it is answered
        self._tele = None         # latest telemetry

    def start(self):
        self._pending, self._upload, self._start_seq, self._tele = [], None, None, None

    # ---- outgoing ---------------------------------------------------------------
    def next_command(self, msg):
        if self._pending:
            desc, build, info = self._pending.pop(0)
            build(msg)
            if info["kind"] == "start":
                self._start_seq = msg.sequence_number
            return desc
        up_ = self._upload
        if up_ is not None:
            now = self._clock()
            if up_.last_sent is None or now - up_.last_sent >= RESEND_S:
                first = up_.last_sent is None
                up_.last_sent = now
                up_.build(msg)
                if first:
                    up_.first_seq = msg.sequence_number
                return up_.desc if first else None
        return None               # heartbeat: sequence number and timestamp only

    # ---- incoming ---------------------------------------------------------------
    def on_telemetry(self, tele):
        self._tele = tele
        c = tele.last_command if tele.HasField("last_command") else None
        up_ = self._upload
        if up_ is not None:
            if (c is not None and not c.accepted and c.command in ("next_position", "planned_path")
                    and up_.first_seq is not None and c.command_sequence >= up_.first_seq):
                log.warning("Robot refused the load: %s", c.reason)
                self._upload = None
            elif (tele.navigation_status == up.NAVIGATION_READY and tele.loaded_path_id == up_.path_id
                    and tele.loaded_waypoint_count == up_.count
                    and c is not None and c.accepted and c.command in ("next_position", "planned_path")
                    and up_.first_seq is not None and c.command_sequence >= up_.first_seq):
                log.info("Robot has %d waypoint(s) loaded%s. Type start to go.", up_.count,
                         " (path %d)" % up_.path_id if up_.path_id else "")
                self._upload = None
            elif self._clock() - up_.t0 > CONFIRM_S:
                log.warning("Robot did not confirm the load within %.0f s", CONFIRM_S)
                self._upload = None
        if self._start_seq is not None and c is not None and c.command == "start" \
                and c.command_sequence >= self._start_seq:
            self._start_seq = None
            if c.accepted:
                log.info("Robot accepted start")
            else:
                log.warning("Robot refused start: %s", c.reason)

    def on_operator_line(self, line):
        """Take one typed line from the dashboard (or from stdin in --plain mode)."""
        words = line.split()
        if not words:
            return
        if words[0].lower() in ("help", "h", "?"):
            log.info("Commands: %s", HELP)
            return
        try:
            desc, build, info = parse(words)
            if info["kind"] == "start":
                desc, build, info = self._check_start(desc, build, info)
        except ValueError as e:
            log.warning("Not sent: %s  (type help)", e)
            return
        kind = info["kind"]
        if kind == "stop":
            self._pending = [(desc, build, info)]   # stop goes first; nothing queued behind it is sent
            self._upload = None
            self._have_load = False
        elif kind == "load":
            self._pending = [x for x in self._pending if x[2]["kind"] != "load"]
            self._upload = _Upload(desc, build, info["path_id"], info["count"], self._clock())
            self._loaded_id, self._have_load = info["path_id"], True
            log.info("%s (waiting for the robot to confirm)", desc)
        else:
            self._pending.append((desc, build, info))

    def _check_start(self, desc, build, info):
        """start is only sent when the robot says it is holding waypoints (no blind starts)."""
        t = self._tele
        if t is None:
            raise ValueError("no telemetry from the robot yet")
        if self._upload is not None:
            raise ValueError("the robot has not confirmed the waypoints yet")
        if t.navigation_status != up.NAVIGATION_READY:
            state = up.NavigationStatus.Name(t.navigation_status).replace("NAVIGATION_", "")
            raise ValueError("nothing is loaded on the robot (it is %s); use goto or path first" % state)
        path_id = info["path_id"] if info["path_id"] is not None else (
            self._loaded_id if self._have_load else t.loaded_path_id)

        def build2(m):
            m.start.path_id = path_id
        return "START path %d" % path_id if path_id else "START", build2, {"kind": "start", "path_id": path_id}


# ---- hooks used by circesoft_comm.py ----------------------------------------
def add_arguments(ap):
    pass


def create(args):
    return KeyboardCommandSource()
