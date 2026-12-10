# Changes in this version

## Link-loss detection and link logging (teammate's circe_comm_fixed3, merged 2026-11-21)
- `ground/circesoft_comm.py`: a watchdog drops the connection after `--silence` s (default 3) without
  telemetry. The dashboard header shows `DISCONNECTED Ns` (e.g. Ethernet unplugged) instead of a stuck
  `CONNECTED`, and the screen is repainted as `LINK DOWN` after a disconnect. The rover reconnects by itself.
- `ground/circesoft_comm.py`: `--stats-file link_stats.csv` (on by default; `''` turns it off) gets one row
  every `--stats-interval` s (default 60) with RTT avg / p99 / max and uplink / downlink loss, and a
  `link_up=0` row for every interval the robot is away.
- `scripts/circebot_comm.py`: `close_timeout=1.0`, so a dead link is dropped in about 1 s instead of about 10 s.
- New laptop tools: `ground/ping_logger.py` (OS ping to the Pi -> CSV) and `ground/plot_link_stats.py`
  (graphs either CSV; needs `pip install matplotlib pandas`).
- Fixed while merging:
  - the first stats row after a (re)connect counted the robot's downlink totals since it started
    (e.g. 161 instead of 23); each connection now counts from its own first telemetry;
  - `start` is `go` again for short (the merge had renamed it `d`); `stop` / `s` unchanged;
  - typing `cable` says again that the robot lays cable by itself;
  - "Connecton" typo in the link-loss message, now "Connection lost: nothing from CirceBot for N s".
- Not taken from that folder: the generated `*_pb2.py` files (each laptop runs protoc for its own
  protobuf version, ground/README.md) and its robot-side files, which predate the 2026-11-16
  cable_mission change below and the 2026-11-19 cable-laptop default address.

## Waypoints and the spool go through cable_mission (2026-11-16)
- `circe_comm/nav.py`: `Mission` no longer cuts legs. On start it sends every loaded waypoint as ONE
  `nav2_msgs/NavigateThroughPoses` goal to circe_nav's `cable_mission/navigate`; waypoint ids are
  reported from the feedback's `number_of_poses_remaining`. Stop cancels that goal and every goal on
  Nav2's `navigate_to_pose` (RViz). Load / start / stop / READY are unchanged.
- `circe_comm/circebot_values_ros.py`: `CableController`, `want_cable` and the `/spool/cmd` publisher are
  gone (cable_mission is the only publisher; this also ends the 1 s re-arm). `/spool/cmd` is read latched.
- `--leg-max`, `--handoff`, `--cable-reserve` and the matching launch arguments are gone: they are
  cable_mission's `mission_leg_max`, `mission_handoff`, `mission_cable_reserve` now.

## Load first, then start
- `proto/CirceSoft2CirceBot.proto`: new `StartCommand start = 15`. `next_position` / `planned_path` now only
  *load*. An empty message (no command) is a heartbeat.
- `proto/CirceBot2CirceSoft.proto`: `NAVIGATION_READY = 6`, `loaded_path_id`, `loaded_waypoint_count`,
  `last_command` (accepted / refused + reason).
- `circe_comm/nav.py`: `Mission.load_path / load_single / start`, READY state; legs are cut from the position at start.
- `circe_comm/circebot_values_ros.py`: loads, start preconditions (e-stop, `map` position, Nav2 up), results in telemetry.
- `ground/circesoft_keyboard.py`: `goto` / `path` load and re-send until the robot confirms; `start` only after that.

## Cable laying is the robot's decision
- `CableController` in `circebot_values_ros.py` publishes `/spool/cmd`: ON while driving, OFF otherwise / e-stop /
  stale reading / reserve (`--cable-reserve`, default 1 m; a mission reaching it is stopped).
- `cable_dispense` from CirceSoft is ignored; the `cable on/off` command is gone from the ground station.
- The 10 Hz downlink keepalive is now an empty heartbeat instead of the cable command.

## Spec items
- Command/heartbeat rate default 20 Hz (spec >= 10 Hz) on the ground station and `ground_echo.py`.
- GPS: last known position kept, `gps_ever_fixed`, `gps_fix_age_s` (needs the GPS switch on, `--gps-on`).
- Loss: counts missing messages (not jumps); robot counts missing downlink messages (`downlink_received/missing`);
  dashboard shows both against the 1 % limit.
- Latency: dashboard adds RTT p99 and max against the 20 ms limit; CSV log has the new columns.
- `current_values.json` keeps the old keys and adds the new ones (see ground/README.md).

## Not done / still open
- Latency and loss still have to be measured on the real tether (use `--log-file`).
- Teensy firmware: battery, cable length, spool state and the `/gps/enabled` switch.
- `/progress` route in the web backend (undefined `grid_pos`) is outside this package.
