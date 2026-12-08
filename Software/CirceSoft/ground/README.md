# CirceSoft ground station (laptop)

This is CirceSoft, updated for the real robot. 

 `circesoft_comm.py` -> the program: WebSocket server, dashboard, typed commands  
 `circesoft_keyboard.py` -> Allows user to type commands that turn into protobuf commands (to be sent)
 `circesoft_values.py` -> scripted scenario (load, start, stop) (can test with `--values circesoft_values` )
 `circesoft_storage.py` -> writes `current_values.json` and the CSV log (saves last telemetry data in case of emergency)

## How to run

On a Linux machine with the workspace built (`colcon build`) within this folder:

```bash
source ~/circe_ws/install/setup.bash
python3 circesoft_comm.py                    # listens on port 8000; the CirceBot connects to it
```

On a laptop without ROS (Windows), generate the protobuf files once, here:

```bash
pip install websockets protobuf
protoc --python_out=. -I ../proto ../proto/CirceBot2CirceSoft.proto ../proto/CirceSoft2CirceBot.proto
python circesoft_comm.py
```

Regenerate them whenever `../proto/` changes. Use a `protoc` that matches your installed
`protobuf` (`protoc --version` vs `pip show protobuf`).

CirceBot side: `ros2 launch circe_bringup circe_bringup.launch.py use_comm:=true comm_url:=ws://<this-laptop>:8000/ws`

## User commands

Type on terminal and press Enter:


 `goto X Y` -> load a waypoint                                              ( short `g` )
 `path X1 Y1 X2 Y2 ...` -> load waypoints (ids are 1, 2, ...)               ( short `p` )
 `start [PATH_ID]` -> CirceBot will start navigation                        ( short `go`)
 `stop [reason]` -> stop navigation and forget path (CirceBot will stop)    ( short `s` )
 `gps LAT LON [ALT]` / `gps off` -> send a GPS reference 
 `help` -> list the commands that the user can type

Map frame: metres from where CirceBot began navigation, +x is leaving front of CirceBot (forward),
+y is to the left of CirceBot. 

- Load waypoint(s) then start. 
- The load is re-sent every 0.5 s until CirceBot's telemetry shows it
- `start` is not sent until CirceBot is NAV READY (has points)
- `stop` stops navigation and cancels a load 
- Between commands every message is an empty heartbeat, 20 per second (`--hz`, spec ≥ 10), so the
  downlink stays continuous (CirceBot will drop a link that is silent for 5 s).
