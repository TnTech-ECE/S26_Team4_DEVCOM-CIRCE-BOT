# GENERATED from config/error_codes.yaml by scripts/generate_error_codes.py. Do not edit; edit the YAML and regenerate.
"""CIRCE error codes. Import from the package: from circe_error_codes import Code."""

from enum import IntEnum
from typing import NamedTuple


class Code(IntEnum):
    """One-byte error codes. The upper hex digit is the subsystem."""
    NONE = 0x00
    CHECK_MISCONFIGURED = 0x01
    CHECK_READ_FAILED = 0x02
    UNKNOWN = 0x03
    LIDAR_RAW_NO_DATA = 0x10
    LIDAR_RAW_RATE_LOW = 0x11
    LIDAR_RAW_RATE_HIGH = 0x12
    LIDAR_MASKED_NO_DATA = 0x13
    LIDAR_MASKED_RATE_LOW = 0x14
    LIDAR_MASKED_RATE_HIGH = 0x15
    LIDAR_FILTERED_NO_DATA = 0x16
    LIDAR_FILTERED_RATE_LOW = 0x17
    LIDAR_FILTERED_RATE_HIGH = 0x18
    CAMERA_DEPTH_NO_DATA = 0x20
    CAMERA_DEPTH_RATE_LOW = 0x21
    CAMERA_DEPTH_RATE_HIGH = 0x22
    IMU_RAW_NO_DATA = 0x23
    IMU_RAW_RATE_LOW = 0x24
    IMU_RAW_RATE_HIGH = 0x25
    IMU_FUSED_NO_DATA = 0x26
    IMU_FUSED_RATE_LOW = 0x27
    IMU_FUSED_RATE_HIGH = 0x28
    ODOM_WHEELS_NO_DATA = 0x30
    ODOM_WHEELS_RATE_LOW = 0x31
    ODOM_WHEELS_RATE_HIGH = 0x32
    EKF_NO_DATA = 0x40
    EKF_RATE_LOW = 0x41
    EKF_RATE_HIGH = 0x42
    SLAM_NO_DATA = 0x43
    SLAM_RATE_LOW = 0x44
    SLAM_RATE_HIGH = 0x45
    NAV2_NOT_ACTIVE = 0x50
    NAV_GOAL_ABORTED = 0x51
    HOST_CPU_HOT = 0x60
    HOST_CPU_OVERHEAT = 0x61
    HOST_UNDERVOLTAGE = 0x62
    HOST_THROTTLED = 0x63
    HOST_CPU_LOAD_HIGH = 0x64
    HOST_MEMORY_HIGH = 0x65
    HOST_MEMORY_CRITICAL = 0x66
    HOST_DISK_HIGH = 0x67
    HOST_DISK_CRITICAL = 0x68
    TEENSY_NOT_CONNECTED = 0x70
    TEENSY_HEARTBEAT_LOST = 0x71
    TEENSY_BAD_FRAMES = 0x72
    TEENSY_TX_DROPPED = 0x73
    TEENSY_PROTOCOL_MISMATCH = 0x74
    ESTOP_PRESSED = 0x80
    ESTOP_LATCHED = 0x81
    PI_WATCHDOG_TRIPPED = 0x82
    SPOOL_CABLE_OUT = 0x90
    SPOOL_FULL = 0x91
    SPOOL_CANNOT_KEEP_UP = 0x92
    SPOOL_SPEED_STALE = 0x93
    SPOOL_STALL = 0x94
    BMS_NO_DATA = 0xA0
    BATTERY_LOW = 0xA1
    BATTERY_CELL_UNDERVOLTAGE = 0xA2
    BATTERY_OVERTEMP = 0xA3
    BATTERY_CELL_IMBALANCE = 0xA4
    BMS_FAULT = 0xA5
    GPS_NO_DATA = 0xB0
    GPS_NO_FIX = 0xB1
    GPS_POOR_ACCURACY = 0xB2
    ULTRASONIC_NO_DATA = 0xC0
    ULTRASONIC_BAD_FRAMES = 0xC1
    ULTRASONIC_OBSTACLE_CLOSE = 0xC2


class Info(NamedTuple):
    code: Code
    name: str
    subsystem: str
    severity: str   # OK | WARN | ERROR
    status: str     # active | planned
    summary: str
    cause: str
    check: str


# Upper hex digit -> subsystem name.
SUBSYSTEMS = {
    0x0: 'General',
    0x1: 'Lidar',
    0x2: 'Camera and IMU',
    0x3: 'Drive base',
    0x4: 'Localization',
    0x5: 'Navigation',
    0x6: 'Computer (Pi)',
    0x7: 'Teensy link',
    0x8: 'Safety',
    0x9: 'Cable spool',
    0xA: 'Battery',
    0xB: 'GPS',
    0xC: 'Ultrasonic',
}

INFO = {
    Code.NONE: Info(
        Code.NONE, 'NONE', 'General', 'OK', 'active',
        'No error.',
        '',
        '',
    ),
    Code.CHECK_MISCONFIGURED: Info(
        Code.CHECK_MISCONFIGURED, 'CHECK_MISCONFIGURED', 'General', 'ERROR', 'active',
        'A health check is set up wrong, so it cannot run.',
        'Typo in circe_diagnostics/config/health_monitor.yaml: bad message type, missing topic, unknown code_prefix, or mismatched limit lists.',
        'The status message names the bad parameter. Fix it in health_monitor.yaml and restart.',
    ),
    Code.CHECK_READ_FAILED: Info(
        Code.CHECK_READ_FAILED, 'CHECK_READ_FAILED', 'General', 'WARN', 'active',
        'A health check could not read its data source.',
        'Permission problem (e.g. user not in the video group for vcgencmd), or a sysfs file that vanished.',
        'The status message has the OS error. Run: groups (look for video).',
    ),
    Code.UNKNOWN: Info(
        Code.UNKNOWN, 'UNKNOWN', 'General', 'ERROR', 'planned',
        'Catch-all for a failure that has no code of its own yet.',
        'Something new went wrong.',
        'Read the status message, then give the failure its own code in this file.',
    ),
    Code.LIDAR_RAW_NO_DATA: Info(
        Code.LIDAR_RAW_NO_DATA, 'LIDAR_RAW_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No scans from the lidar driver on /scan_raw.',
        'Lidar unplugged or not spinning, /dev/rplidar missing, wrong baud rate (must be 115200), or sllidar_node crashed.',
        'ls -l /dev/rplidar; ros2 topic hz /scan_raw; serial_baudrate in circe_bringup/config/lidar_a1.yaml.',
    ),
    Code.LIDAR_RAW_RATE_LOW: Info(
        Code.LIDAR_RAW_RATE_LOW, 'LIDAR_RAW_RATE_LOW', 'Lidar', 'WARN', 'active',
        '/scan_raw is slower than its minimum rate.',
        'Weak USB power or a bad cable slowing the motor, or the Pi is overloaded.',
        'ros2 topic hz /scan_raw. Look for 0x62 (under-voltage) and 0x64 (CPU load).',
    ),
    Code.LIDAR_RAW_RATE_HIGH: Info(
        Code.LIDAR_RAW_RATE_HIGH, 'LIDAR_RAW_RATE_HIGH', 'Lidar', 'WARN', 'active',
        '/scan_raw is faster than its maximum rate.',
        'Two lidar drivers are publishing, usually the stock roverrobotics service running alongside CIRCE.',
        'ros2 topic info -v /scan_raw (count the publishers); systemctl status roverrobotics.',
    ),
    Code.LIDAR_MASKED_NO_DATA: Info(
        Code.LIDAR_MASKED_NO_DATA, 'LIDAR_MASKED_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No scans on /scan (output of scan_sector_filter).',
        'If /scan_raw is fine (no 0x10), scan_sector_filter is not running or is misconfigured.',
        'ros2 node list | grep scan_sector_filter; circe_perception/config/scan_sector_filter.yaml.',
    ),
    Code.LIDAR_MASKED_RATE_LOW: Info(
        Code.LIDAR_MASKED_RATE_LOW, 'LIDAR_MASKED_RATE_LOW', 'Lidar', 'WARN', 'active',
        '/scan is slower than its minimum rate.',
        'Usually follows 0x11 (the raw scan is slow).',
        'Fix 0x11 first; ros2 topic hz /scan.',
    ),
    Code.LIDAR_MASKED_RATE_HIGH: Info(
        Code.LIDAR_MASKED_RATE_HIGH, 'LIDAR_MASKED_RATE_HIGH', 'Lidar', 'WARN', 'active',
        '/scan is faster than its maximum rate.',
        'Two scan_sector_filter nodes, or follows 0x12.',
        'ros2 topic info -v /scan.',
    ),
    Code.LIDAR_FILTERED_NO_DATA: Info(
        Code.LIDAR_FILTERED_NO_DATA, 'LIDAR_FILTERED_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No scans on /scan_filtered (output of scan_pitch_filter). SLAM and Nav2 are blind.',
        'scan_pitch_filter not running or crashed on import (needs numpy and scipy), or /scan is down (0x13).',
        'ros2 node list | grep scan_pitch_filter; check the bringup log for its traceback.',
    ),
    Code.LIDAR_FILTERED_RATE_LOW: Info(
        Code.LIDAR_FILTERED_RATE_LOW, 'LIDAR_FILTERED_RATE_LOW', 'Lidar', 'WARN', 'active',
        '/scan_filtered is slower than its minimum rate.',
        'Follows 0x11/0x14, or scan_pitch_filter is CPU starved.',
        'ros2 topic hz /scan_filtered; look for 0x64.',
    ),
    Code.LIDAR_FILTERED_RATE_HIGH: Info(
        Code.LIDAR_FILTERED_RATE_HIGH, 'LIDAR_FILTERED_RATE_HIGH', 'Lidar', 'WARN', 'active',
        '/scan_filtered is faster than its maximum rate.',
        'Two scan_pitch_filter nodes running.',
        'ros2 topic info -v /scan_filtered.',
    ),
    Code.CAMERA_DEPTH_NO_DATA: Info(
        Code.CAMERA_DEPTH_NO_DATA, 'CAMERA_DEPTH_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No depth frames from the D456.',
        'Camera on a USB 2 cable or port, the stock rover-realsense service holding the camera, or the realsense driver crashed.',
        'lsusb -t (camera should show 5000M); systemctl status rover-realsense; ros2 topic hz /camera/camera/depth/camera_info.',
    ),
    Code.CAMERA_DEPTH_RATE_LOW: Info(
        Code.CAMERA_DEPTH_RATE_LOW, 'CAMERA_DEPTH_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'Depth frames are slower than their minimum rate.',
        'USB bandwidth (USB 2 link), or the Pi is overloaded.',
        'lsusb -t; look for 0x64 and 0x63.',
    ),
    Code.CAMERA_DEPTH_RATE_HIGH: Info(
        Code.CAMERA_DEPTH_RATE_HIGH, 'CAMERA_DEPTH_RATE_HIGH', 'Camera and IMU', 'WARN', 'active',
        'Depth frames are faster than their maximum rate.',
        'Two camera drivers running, or the depth profile in realsense_d456.yaml changed.',
        'ros2 topic info -v /camera/camera/depth/camera_info; circe_bringup/config/realsense_d456.yaml.',
    ),
    Code.IMU_RAW_NO_DATA: Info(
        Code.IMU_RAW_NO_DATA, 'IMU_RAW_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No raw IMU data from the D456 on /camera/camera/imu.',
        'Camera is down (see 0x20) or the gyro/accel streams are disabled in realsense_d456.yaml.',
        'Fix 0x20 first; enable_gyro and enable_accel in circe_bringup/config/realsense_d456.yaml.',
    ),
    Code.IMU_RAW_RATE_LOW: Info(
        Code.IMU_RAW_RATE_LOW, 'IMU_RAW_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'Raw IMU data is slower than its minimum rate.',
        'USB bandwidth or IMU rate settings in realsense_d456.yaml.',
        'ros2 topic hz /camera/camera/imu.',
    ),
    Code.IMU_RAW_RATE_HIGH: Info(
        Code.IMU_RAW_RATE_HIGH, 'IMU_RAW_RATE_HIGH', 'Camera and IMU', 'WARN', 'active',
        'Raw IMU data is faster than its maximum rate.',
        'Two camera drivers running.',
        'ros2 topic info -v /camera/camera/imu.',
    ),
    Code.IMU_FUSED_NO_DATA: Info(
        Code.IMU_FUSED_NO_DATA, 'IMU_FUSED_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No fused IMU data on /imu/data. The EKF has no heading source.',
        'imu_fusion.py (imu_source:=d456) or the BNO055 driver (imu_source:=bno055) is not running. If 0x23 is also active, the camera is the cause.',
        'ros2 node list; ros2 topic hz /imu/data.',
    ),
    Code.IMU_FUSED_RATE_LOW: Info(
        Code.IMU_FUSED_RATE_LOW, 'IMU_FUSED_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        '/imu/data is slower than the EKF needs (60 Hz).',
        'Follows 0x24, or imu_fusion.py is CPU starved.',
        'ros2 topic hz /imu/data; look for 0x64.',
    ),
    Code.IMU_FUSED_RATE_HIGH: Info(
        Code.IMU_FUSED_RATE_HIGH, 'IMU_FUSED_RATE_HIGH', 'Camera and IMU', 'WARN', 'active',
        '/imu/data is faster than its maximum rate.',
        'Two IMU publishers (e.g. imu_fusion.py and the BNO055 driver both running).',
        'ros2 topic info -v /imu/data.',
    ),
    Code.ODOM_WHEELS_NO_DATA: Info(
        Code.ODOM_WHEELS_NO_DATA, 'ODOM_WHEELS_NO_DATA', 'Drive base', 'ERROR', 'active',
        'No wheel odometry on /odometry/wheels.',
        'Rover base off or unplugged, /dev/rover-control missing, the stock roverrobotics service holding the port, or the rover driver crashed.',
        'ls -l /dev/rover-control; systemctl status roverrobotics; ros2 topic hz /odometry/wheels.',
    ),
    Code.ODOM_WHEELS_RATE_LOW: Info(
        Code.ODOM_WHEELS_RATE_LOW, 'ODOM_WHEELS_RATE_LOW', 'Drive base', 'WARN', 'active',
        'Wheel odometry is slower than its minimum rate.',
        'Serial link to the base dropping data, or the Pi is overloaded.',
        'ros2 topic hz /odometry/wheels; look for 0x64.',
    ),
    Code.ODOM_WHEELS_RATE_HIGH: Info(
        Code.ODOM_WHEELS_RATE_HIGH, 'ODOM_WHEELS_RATE_HIGH', 'Drive base', 'WARN', 'active',
        'Wheel odometry is faster than its maximum rate.',
        'Two rover drivers running (CIRCE plus the stock service).',
        'ros2 topic info -v /odometry/wheels; systemctl status roverrobotics.',
    ),
    Code.EKF_NO_DATA: Info(
        Code.EKF_NO_DATA, 'EKF_NO_DATA', 'Localization', 'ERROR', 'active',
        'The EKF is not publishing /odometry/filtered. The spool and Nav2 have no speed or pose.',
        'ekf_filter_node not running, or it has no inputs (0x30 or 0x26).',
        'ros2 node list | grep ekf; fix 0x30/0x26 first; circe_nav/config/localization_ekf.yaml.',
    ),
    Code.EKF_RATE_LOW: Info(
        Code.EKF_RATE_LOW, 'EKF_RATE_LOW', 'Localization', 'WARN', 'active',
        '/odometry/filtered is slower than its minimum rate (EKF runs at 30 Hz).',
        'Pi overloaded, or EKF inputs arriving late.',
        'ros2 topic hz /odometry/filtered; look for 0x64.',
    ),
    Code.EKF_RATE_HIGH: Info(
        Code.EKF_RATE_HIGH, 'EKF_RATE_HIGH', 'Localization', 'WARN', 'active',
        '/odometry/filtered is faster than its maximum rate.',
        'Two EKF nodes running.',
        'ros2 topic info -v /odometry/filtered.',
    ),
    Code.SLAM_NO_DATA: Info(
        Code.SLAM_NO_DATA, 'SLAM_NO_DATA', 'Localization', 'ERROR', 'active',
        'SLAM is not publishing map -> odom. Nav2 cannot plan.',
        'slam_toolbox not activated (it is a lifecycle node), or it gets no scans because /scan_filtered is down (0x16).',
        'ros2 lifecycle get /slam_toolbox (want active [3]); fix 0x16 first.',
    ),
    Code.SLAM_RATE_LOW: Info(
        Code.SLAM_RATE_LOW, 'SLAM_RATE_LOW', 'Localization', 'WARN', 'active',
        'map -> odom is broadcast slower than its minimum rate.',
        'Pi overloaded, or transform_publish_period changed in mapper_params_circe.yaml.',
        'ros2 run tf2_ros tf2_echo map odom; look for 0x64.',
    ),
    Code.SLAM_RATE_HIGH: Info(
        Code.SLAM_RATE_HIGH, 'SLAM_RATE_HIGH', 'Localization', 'WARN', 'active',
        'map -> odom is broadcast faster than its maximum rate.',
        'Two map -> odom publishers (e.g. SLAM plus a static transform).',
        'ros2 run tf2_tools view_frames and look at who broadcasts map -> odom.',
    ),
    Code.NAV2_NOT_ACTIVE: Info(
        Code.NAV2_NOT_ACTIVE, 'NAV2_NOT_ACTIVE', 'Navigation', 'ERROR', 'planned',
        'Nav2 servers are not all active.',
        'A Nav2 server failed to activate, so the lifecycle manager aborted the whole bringup.',
        "The first 'Failed to activate' line in the bringup log.",
    ),
    Code.NAV_GOAL_ABORTED: Info(
        Code.NAV_GOAL_ABORTED, 'NAV_GOAL_ABORTED', 'Navigation', 'WARN', 'planned',
        'Nav2 aborted the current goal.',
        'No path found, or the rover got stuck and recovery behaviours failed.',
        'RViz costmaps around the rover; the bt_navigator log.',
    ),
    Code.HOST_CPU_HOT: Info(
        Code.HOST_CPU_HOT, 'HOST_CPU_HOT', 'Computer (Pi)', 'WARN', 'active',
        'CPU temperature is above the warning limit (70 C on the Pi).',
        'Fan not running, enclosure too closed, or sustained high load.',
        'Fan; airflow; look for 0x64.',
    ),
    Code.HOST_CPU_OVERHEAT: Info(
        Code.HOST_CPU_OVERHEAT, 'HOST_CPU_OVERHEAT', 'Computer (Pi)', 'ERROR', 'active',
        'CPU temperature is above the error limit (80 C on the Pi). The Pi will throttle.',
        'Same as 0x60, worse.',
        'Stop and cool the Pi; check the fan.',
    ),
    Code.HOST_UNDERVOLTAGE: Info(
        Code.HOST_UNDERVOLTAGE, 'HOST_UNDERVOLTAGE', 'Computer (Pi)', 'ERROR', 'active',
        'The Pi is under-voltage right now. It may brown out or corrupt the SD card.',
        'Weak 5 V supply or thin power cable; battery low (see 0xA1).',
        'Pi power supply and cable; battery charge.',
    ),
    Code.HOST_THROTTLED: Info(
        Code.HOST_THROTTLED, 'HOST_THROTTLED', 'Computer (Pi)', 'WARN', 'active',
        'The Pi is throttled or frequency capped right now.',
        'Heat (0x60) or power (0x62).',
        'vcgencmd get_throttled; fix the temperature or power issue.',
    ),
    Code.HOST_CPU_LOAD_HIGH: Info(
        Code.HOST_CPU_LOAD_HIGH, 'HOST_CPU_LOAD_HIGH', 'Computer (Pi)', 'WARN', 'active',
        'CPU usage is above the warning limit (90 %).',
        'RViz or another heavy program running on the Pi, or a node spinning.',
        'htop; run RViz on the laptop, not the Pi.',
    ),
    Code.HOST_MEMORY_HIGH: Info(
        Code.HOST_MEMORY_HIGH, 'HOST_MEMORY_HIGH', 'Computer (Pi)', 'WARN', 'active',
        'Memory use is above the warning limit (85 %).',
        'Large SLAM map, a leaking node, or extra programs.',
        'htop (sort by memory).',
    ),
    Code.HOST_MEMORY_CRITICAL: Info(
        Code.HOST_MEMORY_CRITICAL, 'HOST_MEMORY_CRITICAL', 'Computer (Pi)', 'ERROR', 'active',
        'Memory use is above the error limit (95 %). Nodes may be killed.',
        'Same as 0x65, worse.',
        'htop; restart the offending node.',
    ),
    Code.HOST_DISK_HIGH: Info(
        Code.HOST_DISK_HIGH, 'HOST_DISK_HIGH', 'Computer (Pi)', 'WARN', 'active',
        'Disk use is above the warning limit (85 %).',
        'Rosbags, ~/circe_logs, or build folders filling the disk.',
        'du -sh ~/circe_logs ~/circe_ws/build ~/circe_ws/log; delete old bags.',
    ),
    Code.HOST_DISK_CRITICAL: Info(
        Code.HOST_DISK_CRITICAL, 'HOST_DISK_CRITICAL', 'Computer (Pi)', 'ERROR', 'active',
        'Disk use is above the error limit (95 %). Logging and maps may fail.',
        'Same as 0x67, worse.',
        'Free space now (see 0x67).',
    ),
    Code.TEENSY_NOT_CONNECTED: Info(
        Code.TEENSY_NOT_CONNECTED, 'TEENSY_NOT_CONNECTED', 'Teensy link', 'ERROR', 'planned',
        "The Pi cannot open the Teensy's USB port.",
        'Teensy unplugged, /dev/teensy missing (udev rule 63-teensy.rules), or another program has the port.',
        'ls -l /dev/teensy; lsof /dev/teensy.',
    ),
    Code.TEENSY_HEARTBEAT_LOST: Info(
        Code.TEENSY_HEARTBEAT_LOST, 'TEENSY_HEARTBEAT_LOST', 'Teensy link', 'ERROR', 'planned',
        'The port is open but no Teensy heartbeat for teensy_timeout_s (3 s).',
        'Firmware crashed or hung, or the Teensy is in bootloader mode.',
        '/teensy/heartbeat; status LED; reflash with pio run -t upload.',
    ),
    Code.TEENSY_BAD_FRAMES: Info(
        Code.TEENSY_BAD_FRAMES, 'TEENSY_BAD_FRAMES', 'Teensy link', 'WARN', 'planned',
        'The Teensy is receiving corrupt frames from the Pi (rx_bad rising).',
        'Noisy USB cable, or the Pi and firmware disagree on the protocol (0x74).',
        'Swap the USB cable; the Teensy frame log in ~/circe_logs.',
    ),
    Code.TEENSY_TX_DROPPED: Info(
        Code.TEENSY_TX_DROPPED, 'TEENSY_TX_DROPPED', 'Teensy link', 'WARN', 'planned',
        'The Teensy is dropping frames it should send (tx_dropped rising).',
        'The Pi is not reading fast enough, or the Teensy loop is overloaded.',
        'Look for 0x64; the Teensy heartbeat counters.',
    ),
    Code.TEENSY_PROTOCOL_MISMATCH: Info(
        Code.TEENSY_PROTOCOL_MISMATCH, 'TEENSY_PROTOCOL_MISMATCH', 'Teensy link', 'ERROR', 'planned',
        'Frames from the Teensy have the wrong size for their type.',
        'The firmware and the Pi package were not updated together (protocol.h vs teensy_bridge.py).',
        'Flash the firmware AND colcon build --packages-select circe_teensy.',
    ),
    Code.ESTOP_PRESSED: Info(
        Code.ESTOP_PRESSED, 'ESTOP_PRESSED', 'Safety', 'ERROR', 'planned',
        'The e-stop button is pressed. Drive and spool are stopped.',
        'Someone pressed it, OR the normally-closed e-stop wire is broken (reads the same).',
        'Release the button; if it is up, check the wire to Teensy pin 2.',
    ),
    Code.ESTOP_LATCHED: Info(
        Code.ESTOP_LATCHED, 'ESTOP_LATCHED', 'Safety', 'ERROR', 'planned',
        'The e-stop is released but still latched. Drive and spool stay stopped.',
        'The e-stop latches until it is reset.',
        'Reset with the joystick B button.',
    ),
    Code.PI_WATCHDOG_TRIPPED: Info(
        Code.PI_WATCHDOG_TRIPPED, 'PI_WATCHDOG_TRIPPED', 'Safety', 'ERROR', 'planned',
        'The Teensy heard no Pi heartbeat for 0.75 s and stopped the spool.',
        'teensy_bridge.py stopped or stalled, USB dropped, or heartbeat_hz set below ~4 Hz.',
        'ros2 node list | grep teensy_bridge; heartbeat_hz in circe_teensy/config/teensy_bridge.yaml.',
    ),
    Code.SPOOL_CABLE_OUT: Info(
        Code.SPOOL_CABLE_OUT, 'SPOOL_CABLE_OUT', 'Cable spool', 'ERROR', 'planned',
        '3 m of cable left; the spool has stopped paying out. The rover must stop.',
        'The rover has driven the length of the cable.',
        'Stop the rover now; it will pull on the anchored cable end.',
    ),
    Code.SPOOL_FULL: Info(
        Code.SPOOL_FULL, 'SPOOL_FULL', 'Cable spool', 'WARN', 'planned',
        'The spool is full and will not wind in further.',
        'Rover reversed back past the start, or the cable count is wrong after a Teensy restart.',
        'Stop reversing; reset the cable count if the spool is not really full.',
    ),
    Code.SPOOL_CANNOT_KEEP_UP: Info(
        Code.SPOOL_CANNOT_KEEP_UP, 'SPOOL_CANNOT_KEEP_UP', 'Cable spool', 'ERROR', 'planned',
        'The rover is faster than the spool motor can follow (top speed 150 rpm).',
        'Rover speed above the spool limit, worst near the spool core.',
        'Lower the rover speed limit; check MAX_SPOOL_RAD_S in circe_teensy/src/spool.cpp.',
    ),
    Code.SPOOL_SPEED_STALE: Info(
        Code.SPOOL_SPEED_STALE, 'SPOOL_SPEED_STALE', 'Cable spool', 'WARN', 'planned',
        'The rover speed reading is older than 0.3 s; the spool has stopped.',
        '/odometry/filtered stopped (0x40), or teensy_bridge.py is not forwarding it.',
        'Fix 0x40 first; ros2 topic hz /odometry/filtered.',
    ),
    Code.SPOOL_STALL: Info(
        Code.SPOOL_STALL, 'SPOOL_STALL', 'Cable spool', 'ERROR', 'planned',
        'The spool encoder disagrees with the steps sent: the stepper stalled or missed steps.',
        'Cable snagged, too much tension, motor current too low (TB6600 DIP switches).',
        'Look at the spool for a snag; TB6600 current setting.',
    ),
    Code.BMS_NO_DATA: Info(
        Code.BMS_NO_DATA, 'BMS_NO_DATA', 'Battery', 'ERROR', 'planned',
        'No data from a BMS. Battery state is unknown.',
        'BMS UART wiring, missing isolator, or the BMS is asleep.',
        'Wiring to Serial1 (BMS 0) / Serial2 (BMS 1); /battery/bms_0 and /battery/bms_1.',
    ),
    Code.BATTERY_LOW: Info(
        Code.BATTERY_LOW, 'BATTERY_LOW', 'Battery', 'WARN', 'planned',
        'Battery state of charge is low.',
        'Battery needs charging.',
        'Head home and charge.',
    ),
    Code.BATTERY_CELL_UNDERVOLTAGE: Info(
        Code.BATTERY_CELL_UNDERVOLTAGE, 'BATTERY_CELL_UNDERVOLTAGE', 'Battery', 'ERROR', 'planned',
        'A battery cell is below its safe voltage.',
        'Pack discharged too far, or a weak cell.',
        'Stop and charge; cell voltages on /battery/bms_N.',
    ),
    Code.BATTERY_OVERTEMP: Info(
        Code.BATTERY_OVERTEMP, 'BATTERY_OVERTEMP', 'Battery', 'ERROR', 'planned',
        'A battery pack is over temperature.',
        'High current draw, hot weather, or no airflow.',
        'Stop and let the pack cool.',
    ),
    Code.BATTERY_CELL_IMBALANCE: Info(
        Code.BATTERY_CELL_IMBALANCE, 'BATTERY_CELL_IMBALANCE', 'Battery', 'WARN', 'planned',
        'Cell voltages in a pack differ too much.',
        'Pack needs balancing, or a failing cell.',
        'Cell voltages on /battery/bms_N; balance charge.',
    ),
    Code.BMS_FAULT: Info(
        Code.BMS_FAULT, 'BMS_FAULT', 'Battery', 'ERROR', 'planned',
        'A BMS reports an alarm or protection trip.',
        'Over-current, short circuit, or another BMS protection.',
        'Alarm flags on /battery/bms_N; the JK BMS app.',
    ),
    Code.GPS_NO_DATA: Info(
        Code.GPS_NO_DATA, 'GPS_NO_DATA', 'GPS', 'ERROR', 'planned',
        'No data from the GPS receiver.',
        'GPS unplugged or wired wrong (Serial3, pins 14/15), or wrong baud rate.',
        'Wiring; GPS status on /gps/fix.',
    ),
    Code.GPS_NO_FIX: Info(
        Code.GPS_NO_FIX, 'GPS_NO_FIX', 'GPS', 'WARN', 'planned',
        'GPS data arrives but there is no position fix.',
        'Indoors, antenna blocked, or still acquiring satellites.',
        'Go outdoors with a clear view of the sky and wait a few minutes.',
    ),
    Code.GPS_POOR_ACCURACY: Info(
        Code.GPS_POOR_ACCURACY, 'GPS_POOR_ACCURACY', 'GPS', 'WARN', 'planned',
        'GPS fix is poor (high HDOP or few satellites).',
        'Partly blocked sky, or the antenna is near metal or the Pi.',
        'Satellite count and HDOP on /gps/fix; antenna position.',
    ),
    Code.ULTRASONIC_NO_DATA: Info(
        Code.ULTRASONIC_NO_DATA, 'ULTRASONIC_NO_DATA', 'Ultrasonic', 'ERROR', 'planned',
        'No readings from an ultrasonic sensor.',
        'Sensor unplugged or wired wrong (Serial5 sensor 0, Serial4 sensor 1).',
        'Wiring; /ultrasonic/sensor_0 and /ultrasonic/sensor_1.',
    ),
    Code.ULTRASONIC_BAD_FRAMES: Info(
        Code.ULTRASONIC_BAD_FRAMES, 'ULTRASONIC_BAD_FRAMES', 'Ultrasonic', 'WARN', 'planned',
        'An ultrasonic sensor is sending corrupt readings.',
        'Noise on the wiring, or the two sensors interfering with each other.',
        'bad_frames in the Teensy log; test the sensors one at a time.',
    ),
    Code.ULTRASONIC_OBSTACLE_CLOSE: Info(
        Code.ULTRASONIC_OBSTACLE_CLOSE, 'ULTRASONIC_OBSTACLE_CLOSE', 'Ultrasonic', 'WARN', 'planned',
        'An ultrasonic sensor sees something very close.',
        'Real obstacle, or the sensor sees part of the rover.',
        "Look around the rover; the sensor's mounting angle.",
    ),
}
