# Per-cell terrain from circe_perception/terrain_node: the same grid as /terrain/grid,
# plus each cell's measured ground height. scan_pitch_filter uses it to drop lidar returns
# that land on ground the depth camera has judged drivable (a ramp seen from the floor).
#
# Heights follow terrain_node's convention: world-level (IMU roll/pitch applied) in
# header.frame_id, with base_link at z = 0 (the EKF runs two_d_mode).

std_msgs/Header header      # frame: terrain_node's global_frame (odom)
float32 resolution          # metres per cell
float64 origin_x            # corner of cell [0, 0] in header.frame_id
float64 origin_y
uint32 width
uint32 height
float32[] ground_z          # mean height per cell (m), row-major [y][x]; NaN = not observed
int8[] cost                 # identical to /terrain/grid data: 0-100, -1 = unknown
