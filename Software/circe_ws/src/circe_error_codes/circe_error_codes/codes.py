# GENERATED from config/error_codes.yaml by scripts/generate_error_codes.py. Do not edit; edit the YAML and regenerate.
"""CIRCE error codes. Import from the package: from circe_error_codes import Code."""

from enum import IntEnum
from typing import NamedTuple


class Code(IntEnum):
    """One-byte error codes. The upper hex digit is the subsystem."""
    NONE = 0x00
    CHECK_MISCONFIGURED = 0x01
    CHECK_READ_FAILED = 0x02
    LIDAR_CONNECTED = 0x10
    LIDAR_DISCONNECTED = 0x11
    LIDAR_RAW_STABLE = 0x12
    LIDAR_RAW_RATE_LOW = 0x13
    LIDAR_RAW_NO_DATA = 0x14
    LIDAR_MASKED_STABLE = 0x15
    LIDAR_MASKED_RATE_LOW = 0x16
    LIDAR_MASKED_NO_DATA = 0x17
    LIDAR_FILTERED_STABLE = 0x18
    LIDAR_FILTERED_RATE_LOW = 0x19
    LIDAR_FILTERED_NO_DATA = 0x1A
    CAMERA_CONNECTED = 0x20
    CAMERA_DISCONNECTED = 0x21
    CAMERA_STABLE = 0x22
    CAMERA_RATE_LOW = 0x23
    CAMERA_NO_DATA = 0x24
    IMU_RAW_STABLE = 0x25
    IMU_RAW_RATE_LOW = 0x26
    IMU_RAW_NO_DATA = 0x27
    IMU_FUSED_STABLE = 0x28
    IMU_FUSED_RATE_LOW = 0x29
    IMU_FUSED_NO_DATA = 0x2A
    IMU_ATTITUDE_STABLE = 0x2B
    IMU_ATTITUDE_RATE_LOW = 0x2C
    IMU_ATTITUDE_NO_DATA = 0x2D
    MOTOR_USB_GOOD = 0x30
    MOTOR_RATE_LOW = 0x31
    MOTOR_DISCONNECTED = 0x32
    MOTOR_NO_DATA = 0x33
    MAP_RATE_LOW = 0x40
    MAP_NO_DATA = 0x41
    ODOM_RATE_LOW = 0x42
    ODOM_NO_DATA = 0x43
    TF_MAP_ODOM_RATE_LOW = 0x44
    TF_MAP_ODOM_MISSING = 0x45
    TF_ODOM_BASE_MISSING = 0x46
    TF_SENSOR_MISSING = 0x47
    NAV2_STOPPED = 0x50
    NAV2_GOAL_ABORTED = 0x51
    NAV2_CONTROLLER_RATE_LOW = 0x52
    NAV2_PLANNER_RATE_LOW = 0x53
    NAV2_LOCAL_COSTMAP_RATE_LOW = 0x54
    NAV2_GLOBAL_COSTMAP_RATE_LOW = 0x55
    HOST_POWER_LOW = 0x60
    HOST_USB_POWER_LOW = 0x61
    HOST_HOT = 0x62
    HOST_OVERHEATING = 0x63
    HOST_RAM_HIGH = 0x64
    HOST_RAM_CRITICAL = 0x65
    HOST_DISK_FULL = 0x66
    HOST_CPU_HIGH = 0x67
    TEENSY_DISCONNECTED = 0x70
    ESTOP_PRESSED = 0x80
    WATCHDOG_TRIPPED = 0x81
    CABLE_LOW = 0x90
    STEPPER_UNRESPONSIVE = 0x91
    BATTERY_LOW = 0xA0
    GPS_NO_DATA = 0xB0
    GPS_LOW_SATELLITES = 0xB1
    ULTRASONIC_NO_DATA = 0xC0
    ULTRASONIC_BAD_READINGS = 0xC1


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
    0x3: 'Motor controller',
    0x4: 'SLAM, EKF and TF',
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
        'A health check is set up wrong.',
        'Bad value in health_monitor.yaml.',
        'The status message names the setting. Fix it and restart.',
    ),
    Code.CHECK_READ_FAILED: Info(
        Code.CHECK_READ_FAILED, 'CHECK_READ_FAILED', 'General', 'WARN', 'active',
        "A health check can't read its data.",
        'Permission problem or a missing system file.',
        'The status message has the error. Run: groups (look for video).',
    ),
    Code.LIDAR_CONNECTED: Info(
        Code.LIDAR_CONNECTED, 'LIDAR_CONNECTED', 'Lidar', 'OK', 'active',
        'Lidar is plugged in.',
        '',
        '',
    ),
    Code.LIDAR_DISCONNECTED: Info(
        Code.LIDAR_DISCONNECTED, 'LIDAR_DISCONNECTED', 'Lidar', 'ERROR', 'active',
        'Lidar is not plugged in.',
        'USB cable out or no power.',
        'ls -l /dev/rplidar; the USB cable.',
    ),
    Code.LIDAR_RAW_STABLE: Info(
        Code.LIDAR_RAW_STABLE, 'LIDAR_RAW_STABLE', 'Lidar', 'OK', 'active',
        'Raw scan rate is normal.',
        '',
        '',
    ),
    Code.LIDAR_RAW_RATE_LOW: Info(
        Code.LIDAR_RAW_RATE_LOW, 'LIDAR_RAW_RATE_LOW', 'Lidar', 'WARN', 'active',
        'Raw scan rate is too low.',
        'Weak USB power or a bad cable.',
        'ros2 topic hz /scan_raw.',
    ),
    Code.LIDAR_RAW_NO_DATA: Info(
        Code.LIDAR_RAW_NO_DATA, 'LIDAR_RAW_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No raw scans.',
        'Driver crashed or the lidar is not spinning.',
        'ros2 node list | grep rplidar.',
    ),
    Code.LIDAR_MASKED_STABLE: Info(
        Code.LIDAR_MASKED_STABLE, 'LIDAR_MASKED_STABLE', 'Lidar', 'OK', 'active',
        'Masked scan rate is normal.',
        '',
        '',
    ),
    Code.LIDAR_MASKED_RATE_LOW: Info(
        Code.LIDAR_MASKED_RATE_LOW, 'LIDAR_MASKED_RATE_LOW', 'Lidar', 'WARN', 'active',
        'Masked scan rate is too low.',
        'Usually follows a low raw scan rate (0x13).',
        'ros2 topic hz /scan.',
    ),
    Code.LIDAR_MASKED_NO_DATA: Info(
        Code.LIDAR_MASKED_NO_DATA, 'LIDAR_MASKED_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No masked scans.',
        'scan_sector_filter is not running.',
        'ros2 node list | grep scan_sector_filter.',
    ),
    Code.LIDAR_FILTERED_STABLE: Info(
        Code.LIDAR_FILTERED_STABLE, 'LIDAR_FILTERED_STABLE', 'Lidar', 'OK', 'active',
        'Filtered scan rate is normal.',
        '',
        '',
    ),
    Code.LIDAR_FILTERED_RATE_LOW: Info(
        Code.LIDAR_FILTERED_RATE_LOW, 'LIDAR_FILTERED_RATE_LOW', 'Lidar', 'WARN', 'active',
        'Filtered scan rate is too low.',
        'Follows 0x13 or 0x16, or the filter is short of CPU.',
        'ros2 topic hz /scan_filtered.',
    ),
    Code.LIDAR_FILTERED_NO_DATA: Info(
        Code.LIDAR_FILTERED_NO_DATA, 'LIDAR_FILTERED_NO_DATA', 'Lidar', 'ERROR', 'active',
        'No filtered scans.',
        'scan_pitch_filter is not running, or /scan is down (0x17).',
        'ros2 node list | grep scan_pitch_filter.',
    ),
    Code.CAMERA_CONNECTED: Info(
        Code.CAMERA_CONNECTED, 'CAMERA_CONNECTED', 'Camera and IMU', 'OK', 'active',
        'Camera is plugged in.',
        '',
        '',
    ),
    Code.CAMERA_DISCONNECTED: Info(
        Code.CAMERA_DISCONNECTED, 'CAMERA_DISCONNECTED', 'Camera and IMU', 'ERROR', 'active',
        'Camera is not plugged in.',
        'USB cable out.',
        'lsusb | grep 8086; the USB 3 cable.',
    ),
    Code.CAMERA_STABLE: Info(
        Code.CAMERA_STABLE, 'CAMERA_STABLE', 'Camera and IMU', 'OK', 'active',
        'Camera rate is normal.',
        '',
        '',
    ),
    Code.CAMERA_RATE_LOW: Info(
        Code.CAMERA_RATE_LOW, 'CAMERA_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'Camera rate is too low.',
        'USB 2 link, or the Pi is overloaded.',
        'lsusb -t (camera should show 5000M).',
    ),
    Code.CAMERA_NO_DATA: Info(
        Code.CAMERA_NO_DATA, 'CAMERA_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No camera frames.',
        'Driver crashed, or the stock rover-realsense service holds the camera.',
        'systemctl status rover-realsense; ros2 topic hz /camera/camera/depth/camera_info.',
    ),
    Code.IMU_RAW_STABLE: Info(
        Code.IMU_RAW_STABLE, 'IMU_RAW_STABLE', 'Camera and IMU', 'OK', 'active',
        'Raw IMU rate is normal.',
        '',
        '',
    ),
    Code.IMU_RAW_RATE_LOW: Info(
        Code.IMU_RAW_RATE_LOW, 'IMU_RAW_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'Raw IMU rate is too low.',
        'USB bandwidth or IMU rate settings.',
        'ros2 topic hz /camera/camera/imu.',
    ),
    Code.IMU_RAW_NO_DATA: Info(
        Code.IMU_RAW_NO_DATA, 'IMU_RAW_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No raw IMU data.',
        'Camera is down (0x24) or the gyro/accel streams are off.',
        'enable_gyro and enable_accel in realsense_d456.yaml.',
    ),
    Code.IMU_FUSED_STABLE: Info(
        Code.IMU_FUSED_STABLE, 'IMU_FUSED_STABLE', 'Camera and IMU', 'OK', 'active',
        'Fused IMU rate is normal.',
        '',
        '',
    ),
    Code.IMU_FUSED_RATE_LOW: Info(
        Code.IMU_FUSED_RATE_LOW, 'IMU_FUSED_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'Fused IMU rate is too low.',
        'Follows 0x26, or imu_fusion.py is short of CPU.',
        'ros2 topic hz /imu/data.',
    ),
    Code.IMU_FUSED_NO_DATA: Info(
        Code.IMU_FUSED_NO_DATA, 'IMU_FUSED_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No fused IMU data.',
        'imu_fusion.py or the BNO055 driver is not running.',
        'ros2 node list; ros2 topic hz /imu/data.',
    ),
    Code.IMU_ATTITUDE_STABLE: Info(
        Code.IMU_ATTITUDE_STABLE, 'IMU_ATTITUDE_STABLE', 'Camera and IMU', 'OK', 'active',
        'IMU attitude rate is normal.',
        '',
        '',
    ),
    Code.IMU_ATTITUDE_RATE_LOW: Info(
        Code.IMU_ATTITUDE_RATE_LOW, 'IMU_ATTITUDE_RATE_LOW', 'Camera and IMU', 'WARN', 'active',
        'IMU attitude rate is too low.',
        'Follows 0x26, or imu_fusion.py is short of CPU.',
        'ros2 topic hz /imu/attitude.',
    ),
    Code.IMU_ATTITUDE_NO_DATA: Info(
        Code.IMU_ATTITUDE_NO_DATA, 'IMU_ATTITUDE_NO_DATA', 'Camera and IMU', 'ERROR', 'active',
        'No IMU attitude data.',
        'imu_fusion.py is not running.',
        'ros2 node list | grep imu_fusion.',
    ),
    Code.MOTOR_USB_GOOD: Info(
        Code.MOTOR_USB_GOOD, 'MOTOR_USB_GOOD', 'Motor controller', 'OK', 'active',
        'USB link is good.',
        '',
        '',
    ),
    Code.MOTOR_RATE_LOW: Info(
        Code.MOTOR_RATE_LOW, 'MOTOR_RATE_LOW', 'Motor controller', 'WARN', 'active',
        'Controller rate is too low.',
        'Serial link dropping data, or the Pi is overloaded.',
        'ros2 topic hz /odometry/wheels.',
    ),
    Code.MOTOR_DISCONNECTED: Info(
        Code.MOTOR_DISCONNECTED, 'MOTOR_DISCONNECTED', 'Motor controller', 'ERROR', 'active',
        'Controller is disconnected.',
        'USB cable out or the rover base is off.',
        'ls -l /dev/rover-control; rover power.',
    ),
    Code.MOTOR_NO_DATA: Info(
        Code.MOTOR_NO_DATA, 'MOTOR_NO_DATA', 'Motor controller', 'ERROR', 'active',
        'USB is connected but no data arrives.',
        'Driver crashed, or the stock roverrobotics service holds the port.',
        'systemctl status roverrobotics; ros2 topic hz /odometry/wheels.',
    ),
    Code.MAP_RATE_LOW: Info(
        Code.MAP_RATE_LOW, 'MAP_RATE_LOW', 'SLAM, EKF and TF', 'WARN', 'active',
        'Map publishing is too slow.',
        'SLAM is short of CPU, or map_update_interval changed.',
        'ros2 topic hz /map.',
    ),
    Code.MAP_NO_DATA: Info(
        Code.MAP_NO_DATA, 'MAP_NO_DATA', 'SLAM, EKF and TF', 'ERROR', 'active',
        'Map is not publishing.',
        'slam_toolbox is not active.',
        'ros2 lifecycle get /slam_toolbox.',
    ),
    Code.ODOM_RATE_LOW: Info(
        Code.ODOM_RATE_LOW, 'ODOM_RATE_LOW', 'SLAM, EKF and TF', 'WARN', 'active',
        'Odometry publishing is too slow.',
        'The Pi is overloaded, or EKF inputs are late.',
        'ros2 topic hz /odometry/filtered.',
    ),
    Code.ODOM_NO_DATA: Info(
        Code.ODOM_NO_DATA, 'ODOM_NO_DATA', 'SLAM, EKF and TF', 'ERROR', 'active',
        'Odometry is not publishing.',
        'EKF is not running or has no inputs (0x33, 0x2A).',
        'ros2 node list | grep ekf.',
    ),
    Code.TF_MAP_ODOM_RATE_LOW: Info(
        Code.TF_MAP_ODOM_RATE_LOW, 'TF_MAP_ODOM_RATE_LOW', 'SLAM, EKF and TF', 'WARN', 'active',
        'map -> odom is too slow.',
        'The Pi is overloaded, or transform_publish_period changed.',
        'ros2 run tf2_ros tf2_echo map odom.',
    ),
    Code.TF_MAP_ODOM_MISSING: Info(
        Code.TF_MAP_ODOM_MISSING, 'TF_MAP_ODOM_MISSING', 'SLAM, EKF and TF', 'ERROR', 'active',
        'map -> odom is missing.',
        'slam_toolbox is not active or has no scans (0x1A).',
        'ros2 lifecycle get /slam_toolbox.',
    ),
    Code.TF_ODOM_BASE_MISSING: Info(
        Code.TF_ODOM_BASE_MISSING, 'TF_ODOM_BASE_MISSING', 'SLAM, EKF and TF', 'ERROR', 'active',
        'odom -> base_link is missing.',
        'EKF is down (0x43) or publish_tf is off.',
        'publish_tf in localization_ekf.yaml.',
    ),
    Code.TF_SENSOR_MISSING: Info(
        Code.TF_SENSOR_MISSING, 'TF_SENSOR_MISSING', 'SLAM, EKF and TF', 'ERROR', 'active',
        'A sensor transform is missing.',
        'robot_state_publisher is not running.',
        'ros2 node list | grep robot_state_publisher.',
    ),
    Code.NAV2_STOPPED: Info(
        Code.NAV2_STOPPED, 'NAV2_STOPPED', 'Navigation', 'ERROR', 'active',
        'Nav2 has shut down or a server is down.',
        'A server crashed or failed to activate.',
        "The first 'Failed to activate' line in the bringup log.",
    ),
    Code.NAV2_GOAL_ABORTED: Info(
        Code.NAV2_GOAL_ABORTED, 'NAV2_GOAL_ABORTED', 'Navigation', 'ERROR', 'active',
        'Nav2 aborted the goal; shows the reason.',
        'No path found, or the rover got stuck.',
        'The reason in the status; RViz costmaps.',
    ),
    Code.NAV2_CONTROLLER_RATE_LOW: Info(
        Code.NAV2_CONTROLLER_RATE_LOW, 'NAV2_CONTROLLER_RATE_LOW', 'Navigation', 'WARN', 'active',
        'Controller is missing its rate.',
        'The Pi is overloaded, or a recovery is running.',
        'ros2 topic hz /cmd_vel_nav.',
    ),
    Code.NAV2_PLANNER_RATE_LOW: Info(
        Code.NAV2_PLANNER_RATE_LOW, 'NAV2_PLANNER_RATE_LOW', 'Navigation', 'WARN', 'active',
        'Planner is missing its rate.',
        'Planning is slow, or a recovery is running.',
        'ros2 topic hz /plan.',
    ),
    Code.NAV2_LOCAL_COSTMAP_RATE_LOW: Info(
        Code.NAV2_LOCAL_COSTMAP_RATE_LOW, 'NAV2_LOCAL_COSTMAP_RATE_LOW', 'Navigation', 'WARN', 'active',
        'Local costmap is missing its rate.',
        'The Pi is overloaded.',
        'ros2 topic hz /local_costmap/costmap.',
    ),
    Code.NAV2_GLOBAL_COSTMAP_RATE_LOW: Info(
        Code.NAV2_GLOBAL_COSTMAP_RATE_LOW, 'NAV2_GLOBAL_COSTMAP_RATE_LOW', 'Navigation', 'WARN', 'active',
        'Global costmap is missing its rate.',
        'The Pi is overloaded.',
        'ros2 topic hz /global_costmap/costmap.',
    ),
    Code.HOST_POWER_LOW: Info(
        Code.HOST_POWER_LOW, 'HOST_POWER_LOW', 'Computer (Pi)', 'ERROR', 'active',
        'Pi is not getting full power.',
        'Weak 5 V supply, thin cable, or low battery.',
        'Power supply and cable; battery charge.',
    ),
    Code.HOST_USB_POWER_LOW: Info(
        Code.HOST_USB_POWER_LOW, 'HOST_USB_POWER_LOW', 'Computer (Pi)', 'WARN', 'active',
        'USB ports are short of power.',
        'A USB device drew too much current.',
        'Unplug USB devices one at a time.',
    ),
    Code.HOST_HOT: Info(
        Code.HOST_HOT, 'HOST_HOT', 'Computer (Pi)', 'WARN', 'active',
        'Pi is getting hot or throttling.',
        'Fan not running or poor airflow.',
        'Fan; vcgencmd get_throttled.',
    ),
    Code.HOST_OVERHEATING: Info(
        Code.HOST_OVERHEATING, 'HOST_OVERHEATING', 'Computer (Pi)', 'ERROR', 'active',
        'Pi is overheating.',
        'Same as 0x62, worse.',
        'Stop and cool the Pi; check the fan.',
    ),
    Code.HOST_RAM_HIGH: Info(
        Code.HOST_RAM_HIGH, 'HOST_RAM_HIGH', 'Computer (Pi)', 'WARN', 'active',
        'RAM use is high.',
        'Large SLAM map or a leaking node.',
        'htop (sort by memory).',
    ),
    Code.HOST_RAM_CRITICAL: Info(
        Code.HOST_RAM_CRITICAL, 'HOST_RAM_CRITICAL', 'Computer (Pi)', 'ERROR', 'active',
        'RAM is nearly full.',
        'Same as 0x64, worse.',
        'htop; restart the offending node.',
    ),
    Code.HOST_DISK_FULL: Info(
        Code.HOST_DISK_FULL, 'HOST_DISK_FULL', 'Computer (Pi)', 'ERROR', 'active',
        'Disk is nearly full.',
        'Rosbags, logs or build folders.',
        'du -sh ~/circe_logs ~/circe_ws/log; delete old bags.',
    ),
    Code.HOST_CPU_HIGH: Info(
        Code.HOST_CPU_HIGH, 'HOST_CPU_HIGH', 'Computer (Pi)', 'WARN', 'active',
        'CPU use is high.',
        'Too many nodes on the Pi, or one node spinning.',
        'ros2 run circe_diagnostics cpu_profile.py --seconds 60; htop.',
    ),
    Code.TEENSY_DISCONNECTED: Info(
        Code.TEENSY_DISCONNECTED, 'TEENSY_DISCONNECTED', 'Teensy link', 'ERROR', 'active',
        'Teensy is not connected.',
        'USB cable out or firmware hung.',
        'ls -l /dev/teensy; reflash with pio run -t upload.',
    ),
    Code.ESTOP_PRESSED: Info(
        Code.ESTOP_PRESSED, 'ESTOP_PRESSED', 'Safety', 'ERROR', 'active',
        'E-stop button is pressed.',
        'Pressed or still latched, or the wire is broken.',
        'Release the button, then reset with the joystick B button.',
    ),
    Code.WATCHDOG_TRIPPED: Info(
        Code.WATCHDOG_TRIPPED, 'WATCHDOG_TRIPPED', 'Safety', 'ERROR', 'active',
        'Teensy lost contact with the Pi.',
        'teensy_bridge.py stopped, or USB dropped.',
        'ros2 node list | grep teensy_bridge.',
    ),
    Code.CABLE_LOW: Info(
        Code.CABLE_LOW, 'CABLE_LOW', 'Cable spool', 'WARN', 'active',
        'Under 5 m of cable left.',
        'The rover has driven nearly the whole cable.',
        'Turn back soon; the spool stops at 3 m.',
    ),
    Code.STEPPER_UNRESPONSIVE: Info(
        Code.STEPPER_UNRESPONSIVE, 'STEPPER_UNRESPONSIVE', 'Cable spool', 'ERROR', 'planned',
        'Stepper motor is not responding.',
        'Cable snagged or a driver fault.',
        'Look for a snag; TB6600 current setting.',
    ),
    Code.BATTERY_LOW: Info(
        Code.BATTERY_LOW, 'BATTERY_LOW', 'Battery', 'WARN', 'active',
        'Battery is low.',
        'Battery needs charging.',
        'Head home and charge.',
    ),
    Code.GPS_NO_DATA: Info(
        Code.GPS_NO_DATA, 'GPS_NO_DATA', 'GPS', 'ERROR', 'active',
        'GPS is not sending values.',
        'GPS unplugged or wired wrong.',
        'Wiring to Serial3 (pins 14/15); baud rate.',
    ),
    Code.GPS_LOW_SATELLITES: Info(
        Code.GPS_LOW_SATELLITES, 'GPS_LOW_SATELLITES', 'GPS', 'WARN', 'active',
        'Too few satellites.',
        'Indoors or the antenna is blocked.',
        'Move to open sky and wait.',
    ),
    Code.ULTRASONIC_NO_DATA: Info(
        Code.ULTRASONIC_NO_DATA, 'ULTRASONIC_NO_DATA', 'Ultrasonic', 'ERROR', 'active',
        'Sensor is not sending values.',
        'Sensor unplugged or wired wrong.',
        'Wiring: Serial5 (sensor 0), Serial4 (sensor 1).',
    ),
    Code.ULTRASONIC_BAD_READINGS: Info(
        Code.ULTRASONIC_BAD_READINGS, 'ULTRASONIC_BAD_READINGS', 'Ultrasonic', 'WARN', 'active',
        "Readings don't match the rover's movement.",
        'Sensor stuck or blocked, or it is reading a wall alongside the rover.',
        'Clean the sensor; check its mounting angle.',
    ),
}
