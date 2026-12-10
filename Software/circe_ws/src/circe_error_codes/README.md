# circe_error_codes

<!-- GENERATED from config/error_codes.yaml by scripts/generate_error_codes.py. Do not edit; edit the YAML and regenerate. -->

## 1. What the software does

Defines CIRCE's error codes: one-byte hex numbers (`0x00`-`0xFF`) that name every fault
the rover can report. The upper hex digit is the subsystem, so `0x1_` is always the
lidar and `0x8_` is always safety.

`config/error_codes.yaml` is the only place codes are defined. A generator turns it into:

| File | Used by |
|---|---|
| `circe_error_codes/codes.py` | Python nodes (`circe_diagnostics/health_monitor.py`) |
| `include/circe_error_codes/error_codes.h` | Teensy firmware and any C++ code |
| `README.md` (this file) | people: the code reference below |

`circe_health_monitor` (in `circe_diagnostics`) puts a code on every status it publishes.
In `rqt_robot_monitor` a fault reads `[0x14] no messages on /scan_raw`, and each status
has `Error code` and `Error name` fields. The code's severity in the YAML sets the
status level (OK / WARN / ERROR).

## 2. Dependencies

- ROS 2 Jazzy with `ament_cmake` and `ament_cmake_python` (to build and install).
- Python 3 standard library only, for the installed `circe_error_codes` module.
- PyYAML (`python3-yaml`), only to run the generator.

The C++ header needs only `<stdint.h>`, so the Teensy build (PlatformIO) needs no ROS.

## 3. How to install

From the workspace root (`~/circe_ws`):

```bash
rosdep install --from-paths src/circe_error_codes --ignore-src -y
colcon build --packages-select circe_error_codes circe_diagnostics
source install/setup.bash
```

Build `circe_error_codes` before `circe_diagnostics`, which imports it. colcon does this
automatically because `circe_diagnostics` lists it as a dependency.

## 4. How to run / use

**Read a code.** Find it in the tables below, or from a terminal:

```bash
python3 -c "from circe_error_codes import info; print(info(0x14))"
```

**See codes live.** Start the rover bringup (diagnostics start with it), then:

```bash
ros2 run rqt_robot_monitor rqt_robot_monitor   # tree view
ros2 topic echo /diagnostics_agg               # text, works over SSH
```

**Read a run's log.** Each run of `circe_health_monitor` writes one double-spaced file to
`error_code_logs/`, named for its start time (`2026-11-08_18-20-05.log`). Each entry has
the time, code, what it means, its likely cause and what to check. A code is written when
it appears and marked `CLEARED` when it goes away; stable and connected codes are not
logged. The folder is set by `error_log_dir`
in `circe_diagnostics/config/health_monitor.yaml` (empty turns the log off). Old logs are
not deleted automatically.

**Add or change a code.**

1. Edit `config/error_codes.yaml`. Never reuse a number for a different meaning.
2. Regenerate: `python3 scripts/generate_error_codes.py` (it stops and lists the
   problems if the table has a duplicate or a bad entry).
3. Rebuild, and commit the YAML together with the three generated files.

**Use a code in Python:**

```python
from circe_error_codes import Code, INFO, hex_str
code = Code.LIDAR_RAW_NO_DATA     # 0x14
hex_str(code), INFO[code].severity  # ('0x14', 'ERROR')
```

**Use a code on the Teensy.** Add `-I ../circe_error_codes/include` to `build_flags` in
`circe_teensy/platformio.ini`, then:

```cpp
#include "circe_error_codes/error_codes.h"
uint8_t code = CIRCE_ERR_ESTOP_PRESSED;            // 0x80, send as one byte
Serial.println(circe_error_name(code));            // "ESTOP_PRESSED"
```

**Health-check codes.** Each rate check in `circe_diagnostics/config/health_monitor.yaml`
has a `code_prefix`; `PREFIX_RATE_LOW` or `PREFIX_NO_DATA` must exist here, and
`PREFIX_STABLE` is optional. A missing prefix shows up as `[0x01] misconfigured`.

**Teensy codes.** Start `teensy_bridge.py`, then add `use_teensy:=true` to the bringup.

## Code reference

64 codes: 63 **active** (reported today), 1 **planned** (defined, waiting on hardware or new checks).

| Range | Subsystem |
|---|---|
| `0x0_` | General |
| `0x1_` | Lidar |
| `0x2_` | Camera and IMU |
| `0x3_` | Motor controller |
| `0x4_` | SLAM, EKF and TF |
| `0x5_` | Navigation |
| `0x6_` | Computer (Pi) |
| `0x7_` | Teensy link |
| `0x8_` | Safety |
| `0x9_` | Cable spool |
| `0xA_` | Battery |
| `0xB_` | GPS |
| `0xC_` | Ultrasonic |

### `0x0_` General

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x00` | `NONE` | OK | active | No error. | - | - |
| `0x01` | `CHECK_MISCONFIGURED` | ERROR | active | A health check is set up wrong. | Bad value in health_monitor.yaml. | The status message names the setting. Fix it and restart. |
| `0x02` | `CHECK_READ_FAILED` | WARN | active | A health check can't read its data. | Permission problem or a missing system file. | The status message has the error. Run: groups (look for video). |

### `0x1_` Lidar

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x10` | `LIDAR_CONNECTED` | OK | active | Lidar is plugged in. | - | - |
| `0x11` | `LIDAR_DISCONNECTED` | ERROR | active | Lidar is not plugged in. | USB cable out or no power. | ls -l /dev/rplidar; the USB cable. |
| `0x12` | `LIDAR_RAW_STABLE` | OK | active | Raw scan rate is normal. | - | - |
| `0x13` | `LIDAR_RAW_RATE_LOW` | WARN | active | Raw scan rate is too low. | Weak USB power or a bad cable. | ros2 topic hz /scan_raw. |
| `0x14` | `LIDAR_RAW_NO_DATA` | ERROR | active | No raw scans. | Driver crashed or the lidar is not spinning. | ros2 node list \| grep rplidar. |
| `0x15` | `LIDAR_MASKED_STABLE` | OK | active | Masked scan rate is normal. | - | - |
| `0x16` | `LIDAR_MASKED_RATE_LOW` | WARN | active | Masked scan rate is too low. | Usually follows a low raw scan rate (0x13). | ros2 topic hz /scan. |
| `0x17` | `LIDAR_MASKED_NO_DATA` | ERROR | active | No masked scans. | scan_sector_filter is not running. | ros2 node list \| grep scan_sector_filter. |
| `0x18` | `LIDAR_FILTERED_STABLE` | OK | active | Filtered scan rate is normal. | - | - |
| `0x19` | `LIDAR_FILTERED_RATE_LOW` | WARN | active | Filtered scan rate is too low. | Follows 0x13 or 0x16, or the filter is short of CPU. | ros2 topic hz /scan_filtered. |
| `0x1A` | `LIDAR_FILTERED_NO_DATA` | ERROR | active | No filtered scans. | scan_pitch_filter is not running, or /scan is down (0x17). | ros2 node list \| grep scan_pitch_filter. |

### `0x2_` Camera and IMU

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x20` | `CAMERA_CONNECTED` | OK | active | Camera is plugged in. | - | - |
| `0x21` | `CAMERA_DISCONNECTED` | ERROR | active | Camera is not plugged in. | USB cable out. | lsusb \| grep 8086; the USB 3 cable. |
| `0x22` | `CAMERA_STABLE` | OK | active | Camera rate is normal. | - | - |
| `0x23` | `CAMERA_RATE_LOW` | WARN | active | Camera rate is too low. | USB 2 link, or the Pi is overloaded. | lsusb -t (camera should show 5000M). |
| `0x24` | `CAMERA_NO_DATA` | ERROR | active | No camera frames. | Driver crashed, or the stock rover-realsense service holds the camera. | systemctl status rover-realsense; ros2 topic hz /camera/camera/depth/camera_info. |
| `0x25` | `IMU_RAW_STABLE` | OK | active | Raw IMU rate is normal. | - | - |
| `0x26` | `IMU_RAW_RATE_LOW` | WARN | active | Raw IMU rate is too low. | USB bandwidth or IMU rate settings. | ros2 topic hz /camera/camera/imu. |
| `0x27` | `IMU_RAW_NO_DATA` | ERROR | active | No raw IMU data. | Camera is down (0x24) or the gyro/accel streams are off. | enable_gyro and enable_accel in realsense_d456.yaml. |
| `0x28` | `IMU_FUSED_STABLE` | OK | active | Fused IMU rate is normal. | - | - |
| `0x29` | `IMU_FUSED_RATE_LOW` | WARN | active | Fused IMU rate is too low. | Follows 0x26, or imu_fusion.py is short of CPU. | ros2 topic hz /imu/data. |
| `0x2A` | `IMU_FUSED_NO_DATA` | ERROR | active | No fused IMU data. | imu_fusion.py or the BNO055 driver is not running. | ros2 node list; ros2 topic hz /imu/data. |
| `0x2B` | `IMU_ATTITUDE_STABLE` | OK | active | IMU attitude rate is normal. | - | - |
| `0x2C` | `IMU_ATTITUDE_RATE_LOW` | WARN | active | IMU attitude rate is too low. | Follows 0x26, or imu_fusion.py is short of CPU. | ros2 topic hz /imu/attitude. |
| `0x2D` | `IMU_ATTITUDE_NO_DATA` | ERROR | active | No IMU attitude data. | imu_fusion.py is not running. | ros2 node list \| grep imu_fusion. |

### `0x3_` Motor controller

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x30` | `MOTOR_USB_GOOD` | OK | active | USB link is good. | - | - |
| `0x31` | `MOTOR_RATE_LOW` | WARN | active | Controller rate is too low. | Serial link dropping data, or the Pi is overloaded. | ros2 topic hz /odometry/wheels. |
| `0x32` | `MOTOR_DISCONNECTED` | ERROR | active | Controller is disconnected. | USB cable out or the rover base is off. | ls -l /dev/rover-control; rover power. |
| `0x33` | `MOTOR_NO_DATA` | ERROR | active | USB is connected but no data arrives. | Driver crashed, or the stock roverrobotics service holds the port. | systemctl status roverrobotics; ros2 topic hz /odometry/wheels. |

### `0x4_` SLAM, EKF and TF

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x40` | `MAP_RATE_LOW` | WARN | active | Map publishing is too slow. | SLAM is short of CPU, or map_update_interval changed. | ros2 topic hz /map. |
| `0x41` | `MAP_NO_DATA` | ERROR | active | Map is not publishing. | slam_toolbox is not active. | ros2 lifecycle get /slam_toolbox. |
| `0x42` | `ODOM_RATE_LOW` | WARN | active | Odometry publishing is too slow. | The Pi is overloaded, or EKF inputs are late. | ros2 topic hz /odometry/filtered. |
| `0x43` | `ODOM_NO_DATA` | ERROR | active | Odometry is not publishing. | EKF is not running or has no inputs (0x33, 0x2A). | ros2 node list \| grep ekf. |
| `0x44` | `TF_MAP_ODOM_RATE_LOW` | WARN | active | map -> odom is too slow. | The Pi is overloaded, or transform_publish_period changed. | ros2 run tf2_ros tf2_echo map odom. |
| `0x45` | `TF_MAP_ODOM_MISSING` | ERROR | active | map -> odom is missing. | slam_toolbox is not active or has no scans (0x1A). | ros2 lifecycle get /slam_toolbox. |
| `0x46` | `TF_ODOM_BASE_MISSING` | ERROR | active | odom -> base_link is missing. | EKF is down (0x43) or publish_tf is off. | publish_tf in localization_ekf.yaml. |
| `0x47` | `TF_SENSOR_MISSING` | ERROR | active | A sensor transform is missing. | robot_state_publisher is not running. | ros2 node list \| grep robot_state_publisher. |

### `0x5_` Navigation

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x50` | `NAV2_STOPPED` | ERROR | active | Nav2 has shut down or a server is down. | A server crashed or failed to activate. | The first 'Failed to activate' line in the bringup log. |
| `0x51` | `NAV2_GOAL_ABORTED` | ERROR | active | Nav2 aborted the goal; shows the reason. | No path found, or the rover got stuck. | The reason in the status; RViz costmaps. |
| `0x52` | `NAV2_CONTROLLER_RATE_LOW` | WARN | active | Controller is missing its rate. | The Pi is overloaded, or a recovery is running. | ros2 topic hz /cmd_vel_nav. |
| `0x53` | `NAV2_PLANNER_RATE_LOW` | WARN | active | Planner is missing its rate. | Planning is slow, or a recovery is running. | ros2 topic hz /plan. |
| `0x54` | `NAV2_LOCAL_COSTMAP_RATE_LOW` | WARN | active | Local costmap is missing its rate. | The Pi is overloaded. | ros2 topic hz /local_costmap/costmap. |
| `0x55` | `NAV2_GLOBAL_COSTMAP_RATE_LOW` | WARN | active | Global costmap is missing its rate. | The Pi is overloaded. | ros2 topic hz /global_costmap/costmap. |

### `0x6_` Computer (Pi)

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x60` | `HOST_POWER_LOW` | ERROR | active | Pi is not getting full power. | Weak 5 V supply, thin cable, or low battery. | Power supply and cable; battery charge. |
| `0x61` | `HOST_USB_POWER_LOW` | WARN | active | USB ports are short of power. | A USB device drew too much current. | Unplug USB devices one at a time. |
| `0x62` | `HOST_HOT` | WARN | active | Pi is getting hot or throttling. | Fan not running or poor airflow. | Fan; vcgencmd get_throttled. |
| `0x63` | `HOST_OVERHEATING` | ERROR | active | Pi is overheating. | Same as 0x62, worse. | Stop and cool the Pi; check the fan. |
| `0x64` | `HOST_RAM_HIGH` | WARN | active | RAM use is high. | Large SLAM map or a leaking node. | htop (sort by memory). |
| `0x65` | `HOST_RAM_CRITICAL` | ERROR | active | RAM is nearly full. | Same as 0x64, worse. | htop; restart the offending node. |
| `0x66` | `HOST_DISK_FULL` | ERROR | active | Disk is nearly full. | Rosbags, logs or build folders. | du -sh ~/circe_logs ~/circe_ws/log; delete old bags. |
| `0x67` | `HOST_CPU_HIGH` | WARN | active | CPU use is high. | Too many nodes on the Pi, or one node spinning. | ros2 run circe_diagnostics cpu_profile.py --seconds 60; htop. |

### `0x7_` Teensy link

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x70` | `TEENSY_DISCONNECTED` | ERROR | active | Teensy is not connected. | USB cable out or firmware hung. | ls -l /dev/teensy; reflash with pio run -t upload. |

### `0x8_` Safety

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x80` | `ESTOP_PRESSED` | ERROR | active | E-stop button is pressed. | Pressed or still latched, or the wire is broken. | Release the button, then reset with the joystick B button. |
| `0x81` | `WATCHDOG_TRIPPED` | ERROR | active | Teensy lost contact with the Pi. | teensy_bridge.py stopped, or USB dropped. | ros2 node list \| grep teensy_bridge. |

### `0x9_` Cable spool

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0x90` | `CABLE_LOW` | WARN | active | Under 5 m of cable left. | The rover has driven nearly the whole cable. | Turn back soon; the spool stops at 3 m. |
| `0x91` | `STEPPER_UNRESPONSIVE` | ERROR | planned | Stepper motor is not responding. | Cable snagged or a driver fault. | Look for a snag; TB6600 current setting. |

### `0xA_` Battery

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0xA0` | `BATTERY_LOW` | WARN | active | Battery is low. | Battery needs charging. | Head home and charge. |

### `0xB_` GPS

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0xB0` | `GPS_NO_DATA` | ERROR | active | GPS is not sending values. | GPS unplugged or wired wrong. | Wiring to Serial3 (pins 14/15); baud rate. |
| `0xB1` | `GPS_LOW_SATELLITES` | WARN | active | Too few satellites. | Indoors or the antenna is blocked. | Move to open sky and wait. |

### `0xC_` Ultrasonic

| Code | Name | Severity | Status | Meaning | Likely cause | What to check |
|---|---|---|---|---|---|---|
| `0xC0` | `ULTRASONIC_NO_DATA` | ERROR | active | Sensor is not sending values. | Sensor unplugged or wired wrong. | Wiring: Serial5 (sensor 0), Serial4 (sensor 1). |
| `0xC1` | `ULTRASONIC_BAD_READINGS` | WARN | active | Readings don't match the rover's movement. | Sensor stuck or blocked, or it is reading a wall alongside the rover. | Clean the sensor; check its mounting angle. |
