# circe_comm

The robot end of the link between CIRCE and CirceSoft, the ground-station front end.

It is built on the CirceSoft team's code and keeps its two-part design:

- `scripts/circebot_comm.py` owns the WebSocket, sequence numbers, timestamps and RTT.
  It is the robot-side partner of CirceSoft's `circesoft_comm.py` and works the same way:
  it loads a *values module* that supplies the data.
- `circe_comm/circebot_values_ros.py` is that values module for the real robot. It is the
  team's ROS bridge (`RobotState`, `RosIO`, `RosRobot`, `TOPICS`) with the fake-robot topics
  replaced by CIRCE's real ones, and Nav2, TF and the error codes added. Its docstring lists
  what changed.
- `circe_comm/nav.py` (waypoints → one cable_mission goal) and `circe_comm/errors.py` (`/diagnostics` →
  error codes) are helpers the bridge uses.

```
CirceSoft (laptop)                         CIRCE (Pi)
  WebSocket server  <── telemetry ───  circebot_comm.py ── circebot_values_ros.py <── TF, /odometry/filtered, /diagnostics, ...
                    ─── commands ───>                                              ──> cable_mission/navigate ──> Nav2 legs, /spool/cmd
```

Waypoints go to circe_nav's `cable_mission.py` as one `nav2_msgs/NavigateThroughPoses` goal on
`cable_mission/navigate` (a goto is one pose, a path several). cable_mission cuts them into Nav2
legs and is the only node that publishes `/spool/cmd`, so `use_mission` must be on with `use_comm`.

The laptop end, the team's ground-station program with its terminal dashboard and a
prompt for typing commands, is in [`ground/`](ground/README.md).

The test-only files from the team's `CommROSTest/` folder (`fake_robot_node.py`,
`selftest_no_ros.py`) are not part of this package; that folder is left as it was.

## Run it

```bash
# once per machine
sudo apt install python3-websockets python3-protobuf protobuf-compiler

# on the robot, with the rest of the stack. The default address is the laptop on the
# direct cable, ws://192.168.50.1:8000/ws (the Pi's circe-dhcp gives any laptop .1)
ros2 launch circe_bringup circe_bringup.launch.py use_comm:=true
ros2 launch circe_bringup circe_bringup.launch.py use_comm:=true comm_url:=ws://<laptop-ip>:8000/ws

# on its own (the stack is already running), or against the simulator
ros2 launch circe_comm circe_comm.launch.py                 # cable laptop
ros2 launch circe_comm circe_comm.launch.py url:=ws://<laptop-ip>:8000/ws
ros2 launch circe_comm circe_comm.launch.py url:=ws://127.0.0.1:8000/ws use_sim_time:=true

# directly, with any option (see --help for the full list)
ros2 run circe_comm circebot_comm.py --url ws://<laptop-ip>:8000/ws --gps-on
```

It keeps retrying until CirceSoft answers, and reconnects by itself after a drop. Every
5 s it logs one status line (rate, RTT, position, navigation state, current error).

Settings are command-line options, as in the team's code, not ROS parameters. The launch
file passes the common ones (`url`, `hz`, `on_link_loss`, `use_sim_time`). Leg length,
handoff and cable reserve belong to cable_mission (`mission_leg_max`, `mission_handoff`,
`mission_cable_reserve` in `circe_bringup.launch.py`). Topic names are in `TOPICS` at the top of `circebot_values_ros.py`; change
one there or with `--topic key=/new/name`.

To test without the front end, `ground_echo.py` is a small stand-in for CirceSoft. It
prints the telemetry it receives as JSON and sends what you type:

```bash
ros2 run circe_comm ground_echo.py            # listens on port 8000
goto 2 0            # LOAD one waypoint at x=2, y=0 (the rover waits)
path 2 0 2 2 0 2    # LOAD three waypoints
start               # now drive them
stop
```

## Coordinates

Waypoints and the reported position are in the SLAM `map` frame (so loading before the robot has started is fine: the frame is where the rover was switched on), in metres:

- the origin is where the rover was when it started;
- +x is the direction it faced at start-up, +y is to its left;
- `heading_deg` is clockwise from +y (0 = +y, 90 = +x). The rover has no compass, so
  this is **not** a true-north heading.

GPS is optional. Navigation never uses it; the rover drives on wheel odometry, the IMU,
the lidar and SLAM. When the GPS switch is on, `gps_status` carries the fix.

## Telemetry: where each field comes from

| Field | Source |
|---|---|
| `current_position`, `heading_deg` | TF `map` → `base_link` |
| `current_velocity` | `/odometry/filtered`, turned into the map frame |
| `loaded_path_id`, `loaded_waypoint_count` | the waypoints the rover holds while `navigation_status` is READY |
| `last_command` | the robot's answer to the last load / start / stop: accepted or refused, and why |
| `downlink_received`, `downlink_missing` | command-stream messages the robot got, and sequence numbers that never arrived |
| `battery_percent`, `battery_voltage_v`, `battery_valid` | `/battery/bms_0`, `/battery/bms_1` (Teensy); the emptier pack |
| `cable_remaining_m`, `cable_valid` | `/spool/cable_remaining` (Teensy) |
| `cable_dispense_status` | derived: no reading → UNKNOWN; e-stop or empty → FAULT; last `/spool/cmd` true → DISPENSING (the robot sets `/spool/cmd` itself, see below) |
| `gps_status` | `/gps/enabled` (the switch) and `/gps/fix`; the last good position is kept when the fix is lost, with `gps_ever_fixed` and `gps_fix_age_s` |
| `navigation_status`, `active_path_id`, `current_waypoint_id` | the mission this node is running |
| `nav_progress` | Nav2 feedback: distance and time left to the target waypoint, recoveries, failure reason |
| `active_errors`, `circe_error_code` | every warning and error on `/diagnostics` that has a CIRCE error code |
| `diagnostics_level` | `/diagnostics_toplevel_state` |
| `error_code`, `error_message` | the single worst error, mapped onto the short enum (below) |
| `estop_active` | `/odom_watchdog/estop` or `/soft_estop/status` |

A reading older than 3 s is reported as **not valid** (`battery_valid`, `cable_valid`),
never as its last value and never as 0.

### The short `error_code`

It shows one problem, picked in this order:

1. no robot position (`ERROR_UNKNOWN`), nothing heard from CirceSoft for 2 s
   (`ERROR_COMMUNICATION_FAILURE`), navigation failed (`ERROR_NAVIGATION_FAILED`);
2. the worst **error** from the health monitor, mapped by subsystem: motor controller →
   `MOTOR_FAILURE`, navigation → `NAVIGATION_FAILED`, Teensy link → `COMMUNICATION_FAILURE`,
   cable spool → `CABLE_DISPENSER`, battery → `LOW_BATTERY`, GPS → `GPS_UNAVAILABLE`,
   anything else → `UNKNOWN`. The message is `[0x14] LIDAR_RAW_NO_DATA: detail`;
3. plain readings: cable fault, battery under 20 %, GPS on without a fix.

Warnings never set `error_code`; they are in `active_errors`. GPS errors are hidden when
the GPS switch is off.

## Commands: load first, then start

Waypoints are **loaded**, not driven. The rover holds them (`navigation_status` READY, with
`loaded_path_id` / `loaded_waypoint_count`) and moves only when it receives `start`.

| Command | Effect |
|---|---|
| `next_position` | Load one waypoint (path id 0). |
| `planned_path` | Load the waypoints, in order. `current_waypoint_id` reports each one's own id as it is reached. |
| `start` (`path_id`) | Drive what is loaded. `path_id` 0 = whatever is loaded; a different id is refused. Starting again while driving is harmless. |
| `stop` | Cancel every Nav2 goal, including one sent from RViz, and forget what was loaded. The rover halts. |
| `gps_position` | Republished, latched, on `/circe/gps_reference`. Nothing uses it yet. |
| `cable_dispense` | **Ignored** (deprecated). The robot lays cable by itself. |

A message with no command is a heartbeat: it only carries the sequence number and timestamp,
and keeps the downlink at the command rate.

Every load, start and stop is answered in `last_command`:

| Refused because | Reason text |
|---|---|
| a load while driving | `already driving: stop first, then load a new path` |
| a start with nothing loaded | `no waypoints loaded` |
| a start for another path | `path 5 is loaded, not 9` |
| a start with the e-stop latched | `e-stop is engaged` |
| a start without a `map` position | `no robot position in 'map' (is SLAM running?)` |
| a start without cable_mission | `cable_mission is not running (no cable_mission/navigate action server)` |
| an empty or non-numeric waypoint | `no waypoints` / `waypoint N has no valid position` |

Sending the same load again changes nothing, so CirceSoft re-sends it until the telemetry shows
it arrived. Things worth knowing:

- **Far waypoints are driven in legs, by cable_mission.** Nav2's map window reaches about
  15 m, so a waypoint further than `leg_max` (10 m) becomes several goals on a straight line,
  cut from where the rover is when it sets off for that waypoint. The next leg of the same
  waypoint is sent 3 m early so the rover does not pause; each waypoint itself needs a full
  arrival. If a leg point lands where the rover cannot go, Nav2 gives up and the mission
  fails, with cable_mission's reason in `failure_reason`.
- **One path at a time.** A new load while driving is refused here, and cable_mission
  rejects a second goal. The rover does not drive home afterwards.
- **If the link drops, the rover finishes the waypoints it already has** (Nav2 keeps
  avoiding obstacles). Use `--on-link-loss cancel` to stop instead.
- **Stopping this program does not stop the rover.** cable_mission finishes the path.
- A failed mission stays `NAVIGATION_FAILED`, with the reason in
  `nav_progress.failure_reason`, until the next command.

## Cable laying: the robot decides

CirceSoft does not switch the spool, and neither does this bridge any more: circe_nav's
`cable_mission.py` is the only node that publishes `/spool/cmd` (latched, only on a change).
See its docstring. In short:

- **ON** once a goal is running and the cable exit point is really moving (≥ 0.05 m/s,
  turning in place counts). It stays on through short pauses (leg hand-off, a Nav2 recovery).
- **OFF** when no goal is running (finished, stopped, failed), when the e-stop is latched,
  when the spool reading is older than 3 s, or when only the reserve is left.
- **Reserve** (`mission_cable_reserve`, default 1 m) is never dispensed. A mission that reaches
  it is **aborted** (`cable reserve reached (N m left)`). Without a spool reading the mission
  is not stopped, but the spool stays off.
- A Teensy spool stall is re-armed up to 3 times per mission; one more aborts the mission so
  the rover does not drag the tether.

`cable_dispense_status` reports what `/spool/cmd` says (read latched, so it is right even
when this bridge starts after cable_mission).

## For the CirceSoft side

- `proto/` is the one copy of the message definitions. After a change, regenerate the
  `*_pb2.py` files on the laptop: `protoc --python_out=. -I proto proto/*.proto`.
- Fields 30 and up in `CirceBot2CirceSoft` are new. An old reader ignores them, so the
  existing server works unchanged.
- Show "no data" when `battery_valid` or `cable_valid` is false.
- Send a message at the command rate (20 Hz default, spec ≥ 10 Hz); between commands an empty
  heartbeat is enough. After 5 s of silence the robot drops the connection and reconnects.
- A load is only confirmed when the telemetry shows READY with the same `loaded_path_id` and
  `loaded_waypoint_count` **and** `last_command` is that command, accepted. Send `start` after that.
- Show `last_command.reason` when a command is refused.

## Not there yet

These read "not valid" or "unknown" until the Teensy work lands:

- battery, cable length and GPS: the Teensy firmware has those modules switched off, and
  `teensy_bridge` is not part of the bringup;
- the GPS switch: nothing publishes `/gps/enabled` yet, so GPS counts as off unless the
  program is started with `--gps-on`;
- the real spool state (running, at reserve, fault): the Teensy does not publish it.

## Layout and tests

```
proto/                              message definitions (both directions)
scripts/circebot_comm.py            the program: WebSocket client (team's design)
circe_comm/circebot_values_ros.py   the robot's data: ROS <-> protobuf (team's bridge)
circe_comm/nav.py, errors.py        Nav2 goals and error codes, used by the bridge
circe_comm/pb.py                    the generated protobuf modules
ground/                             the ground station (laptop): dashboard + typed commands
scripts/ground_echo.py              minimal stand-in ground station for scripted tests
test/                               unit tests, no robot needed
```

`colcon test --packages-select circe_comm` runs the tests (it needs `python3-websockets`).
The team's two files keep their own code style, so the style check (flake8) skips them;
a separate check, `flake8_teammate`, still catches real mistakes in them. CMake generates
the `*_pb2.py` files with `/usr/bin/protoc` so they match the apt protobuf runtime.
