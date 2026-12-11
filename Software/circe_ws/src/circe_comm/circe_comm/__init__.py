"""
CirceBot <-> CirceSoft link: robot telemetry out, waypoint commands in.

    circebot_values_ros  the robot's data: ROS topics, TF and Nav2 <-> protobuf
    nav                  waypoint commands -> Nav2 NavigateToPose goals (used by it)
    errors               /diagnostics -> list of active CIRCE error codes (used by it)
    pb                   the generated protobuf modules

scripts/circebot_comm.py is the program: it owns the WebSocket and drives circebot_values_ros.
"""
