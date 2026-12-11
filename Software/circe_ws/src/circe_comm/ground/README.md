# CirceSoft ground station (laptop side)

The CirceSoft team's ground-station program, updated for the real robot. It is the other
end of `scripts/circebot_comm.py` (which runs on the rover). The original is in
`CommROSTest/` and is left unchanged; this copy:

- shows the new telemetry on the terminal dashboard;
- lets the operator **type commands** at a prompt instead of replaying a fixed script;
- builds against `../proto/`, the one copy of the message definitions.

| File | What it is |
|---|---|
| `circesoft_comm.py` | the program: WebSocket server, dashboard, typed commands (from her `circesoft_comm5.py`) |
| `circesoft_keyboard.py` | new: turns typed commands into protobuf commands (the default) |
| `circesoft_values.py` | her scripted scenario (load, start, stop), still available with `--values circesoft_values` |
| `circesoft_storage.py` | hers, unchanged: writes `current_values.json` and the CSV log |

## Run it

On a Linux machine with the workspace built (`colcon build`), from this folder:

```bash
source ~/circe_ws/install/setup.bash
python3 circesoft_comm.py                    # listens on port 8000; the rover connects to it
```

On a laptop without ROS (Windows works too), generate the protobuf files once, here:

```bash
pip install websockets protobuf
protoc --python_out=. -I ../proto ../proto/CirceBot2CirceSoft.proto ../proto/CirceSoft2CirceBot.proto
python circesoft_comm.py
```

Regenerate them whenever `../proto/` changes. Use a `protoc` that matches your installed
`protobuf` (`protoc --version` vs `pip show protobuf`).

The rover side: `ros2 launch circe_bringup circe_bringup.launch.py use_comm:=true` when this
laptop is on the rover's Ethernet cable (it gets 192.168.50.1, the default address); otherwise
add `comm_url:=ws://<this-laptop>:8000/ws`.

## Typing commands

Type at the `> ` line at the bottom of the dashboard and press Enter:

| Command | Does |
|---|---|
| `goto X Y` | **load** one point (map frame, metres); the rover waits — short `g` |
| `goto X Y ID` | same, with your own waypoint id |
| `path X1 Y1 X2 Y2 ...` | **load** the points in order; ids are 1, 2, ... — short `p` |
| `start [PATH_ID]` | drive what is loaded — short `go` |
| `stop [reason]` | cancel navigation and forget the load; the rover halts — short `s` |
| `gps LAT LON [ALT]` / `gps off` | send a GPS reference |
| `help` | list the commands in EVENTS |

Map frame: metres from where the rover started, +x = the way it faced at start-up,
+y = to its left. Backspace edits, Esc or Ctrl-U clears the line, Ctrl-C quits.

- **Load, then start.** `goto` / `path` only load. The load is re-sent every 0.5 s until the
  robot's telemetry shows it (`Robot has N waypoint(s) loaded. Type start to go.`); if the robot
  refuses it, EVENTS shows the reason. `start` is not sent until the robot says it holds
  waypoints (NAV READY), and it names the path it expects, so a wrong path can never start.
- `stop` jumps ahead of anything still waiting to be sent, drops it, and cancels a load that is
  still being confirmed.
- What was sent appears in EVENTS as `TX [...]`; a typo shows `Not sent: ...`.
- There is no cable command: the robot lays cable by itself (the CABLE line shows what it is doing).
- Between commands every message is an empty heartbeat, 20 per second (`--hz`, spec ≥ 10), so the
  downlink stays continuous (the rover drops a link that is silent for 5 s).
- Commands typed while the rover is not connected are not queued; EVENTS says so.
- `go` is short for `start` and `s` for `stop`.

With `--plain` (or input piped in), type a command and press Enter in the scrolling log.

## The dashboard

New since `circesoft_comm5.py`:

- **SPEED** next to the velocity components.
- **BATTERY** with voltage; **BATTERY / CABLE "no data"** when the rover has no fresh
  reading, instead of a misleading 0.
- **LOADED** while the robot waits for `start`: which path and how many waypoints.
- **LAST CMD**: the robot's answer to the last load / start / stop, in red with the reason if refused.
- **LOSS**: uplink messages that never arrived (from sequence numbers) and the robot's own count of
  missing downlink messages, each against the 1 % limit; **LATENCY** shows average one-way, RTT p99 and max
  against the 20 ms limit.
- **GPS** keeps the last known position and its age when the fix is lost.
- **PATH / PROGRESS** while driving: waypoint reached, next waypoint, waypoints to go,
  metres left, ETA, time driving, Nav2 recoveries.
- **REASON** after a failure or a stop.
- **GPS OFF** when the GPS switch is off for the run (not a red "NO FIX").
- **E-STOP ENGAGED** when the hardware or soft e-stop is latched.
- **HEALTH**: the robot's overall diagnostics level and every active warning/error with
  its CIRCE code (`[0x14] LIDAR_RAW_NO_DATA ...`), worst first, up to 4 listed.
- The **COMMANDS** help line and the **> prompt**.
- **DISCONNECTED Ns** in the header (in red) as soon as telemetry stops for 1.5 s, e.g. when the
  Ethernet cable is unplugged. After `--silence` s (default 3) the connection is dropped and the
  screen shows **LINK DOWN - waiting for CirceBot**; the rover reconnects by itself when the link
  is back.

## Link logging

- `link_stats.csv` (`--stats-file`, on by default; `--stats-file ''` turns it off) gets one row
  every `--stats-interval` s (default 60): link up or down, messages, uplink / downlink loss and
  RTT avg / p99 / max. An interval with the robot away is a `link_up=0` row, so a cable pull shows
  in the graph. Rows are appended, across runs.
- `python3 ping_logger.py` pings the Pi into a CSV (OS ping; works without the dashboard).
- `python3 plot_link_stats.py link_stats.csv` graphs either CSV
  (needs `pip install matplotlib pandas`).

EVENTS shrinks to fit the terminal height. A window of about 45 rows shows everything.

`current_values.json` (for the web front end) keeps all the original keys and adds new ones:
`NavigationStatus`, `ReadyToStart`, `LoadedPathId`, `LoadedWaypointCount`, `ActivePathId`,
`CurrentWaypointId`, `GpsEnabled`, `GpsFixValid`, `GpsEverFixed`, `GpsLatitude`, `GpsLongitude`,
`GpsAltitude`, `GpsFixAgeSeconds`, `BatteryValid`, `CableValid`, `EstopActive`, `ErrorMessage`,
`LastCommand`, `LastCommandAccepted`, `LastCommandReason`, `DownlinkMissing`.
`cableDispenseCommand` is now what the robot is doing (the same as `cableDispenseStatus`).
The CSV log (`--log-file`) has matching new columns, for checking the rate, latency and loss limits.
