# Cable spool state: the Teensy's SPOOL_STATUS frame (include/protocol.h in circe_teensy),
# or circe_gazebo's spool_sim running the same firmware. Positive speed = paying out.

std_msgs/Header header

float32 cable_on_m       # cable still on the drum
float32 radius_m         # wound radius the speed model is using
float32 target_rad_s     # drum speed target from rover speed; 0 whenever it must not turn
float32 measured_rad_s   # drum speed from the encoder

# SpoolFlags
bool run                 # armed, Pi alive, odometry fresh
bool at_reserve          # stopped paying out: only the tied-off reserve is left
bool full                # stopped winding in: drum full
bool saturated           # rover faster than the drum can follow
bool stall               # drum lost track of its target; latched until /spool/cmd true
bool lagging             # drum falling behind its target (stall coming): slow the rover
