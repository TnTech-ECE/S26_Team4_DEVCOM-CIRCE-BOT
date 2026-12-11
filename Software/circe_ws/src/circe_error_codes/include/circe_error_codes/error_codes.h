// GENERATED from config/error_codes.yaml by scripts/generate_error_codes.py. Do not edit; edit the YAML and regenerate.
//
// CIRCE error codes for the Teensy firmware. Same numbers as the Pi side
// (circe_error_codes Python module). Send the code as one byte.
#pragma once

#include <stdint.h>

// Same values as diagnostic_msgs/DiagnosticStatus levels.
enum CirceSeverity : uint8_t {
  CIRCE_SEV_OK = 0,
  CIRCE_SEV_WARN = 1,
  CIRCE_SEV_ERROR = 2,
};

// Upper hex digit = subsystem:
//   0x0_  General
//   0x1_  Lidar
//   0x2_  Camera and IMU
//   0x3_  Motor controller
//   0x4_  SLAM, EKF and TF
//   0x5_  Navigation
//   0x6_  Computer (Pi)
//   0x7_  Teensy link
//   0x8_  Safety
//   0x9_  Cable spool
//   0xA_  Battery
//   0xB_  GPS
//   0xC_  Ultrasonic
enum CirceErrorCode : uint8_t {
  CIRCE_ERR_NONE                         = 0x00,
  CIRCE_ERR_CHECK_MISCONFIGURED          = 0x01,
  CIRCE_ERR_CHECK_READ_FAILED            = 0x02,
  CIRCE_ERR_LIDAR_CONNECTED              = 0x10,
  CIRCE_ERR_LIDAR_DISCONNECTED           = 0x11,
  CIRCE_ERR_LIDAR_RAW_STABLE             = 0x12,
  CIRCE_ERR_LIDAR_RAW_RATE_LOW           = 0x13,
  CIRCE_ERR_LIDAR_RAW_NO_DATA            = 0x14,
  CIRCE_ERR_LIDAR_MASKED_STABLE          = 0x15,
  CIRCE_ERR_LIDAR_MASKED_RATE_LOW        = 0x16,
  CIRCE_ERR_LIDAR_MASKED_NO_DATA         = 0x17,
  CIRCE_ERR_LIDAR_FILTERED_STABLE        = 0x18,
  CIRCE_ERR_LIDAR_FILTERED_RATE_LOW      = 0x19,
  CIRCE_ERR_LIDAR_FILTERED_NO_DATA       = 0x1A,
  CIRCE_ERR_CAMERA_CONNECTED             = 0x20,
  CIRCE_ERR_CAMERA_DISCONNECTED          = 0x21,
  CIRCE_ERR_CAMERA_STABLE                = 0x22,
  CIRCE_ERR_CAMERA_RATE_LOW              = 0x23,
  CIRCE_ERR_CAMERA_NO_DATA               = 0x24,
  CIRCE_ERR_IMU_RAW_STABLE               = 0x25,
  CIRCE_ERR_IMU_RAW_RATE_LOW             = 0x26,
  CIRCE_ERR_IMU_RAW_NO_DATA              = 0x27,
  CIRCE_ERR_IMU_FUSED_STABLE             = 0x28,
  CIRCE_ERR_IMU_FUSED_RATE_LOW           = 0x29,
  CIRCE_ERR_IMU_FUSED_NO_DATA            = 0x2A,
  CIRCE_ERR_IMU_ATTITUDE_STABLE          = 0x2B,
  CIRCE_ERR_IMU_ATTITUDE_RATE_LOW        = 0x2C,
  CIRCE_ERR_IMU_ATTITUDE_NO_DATA         = 0x2D,
  CIRCE_ERR_MOTOR_USB_GOOD               = 0x30,
  CIRCE_ERR_MOTOR_RATE_LOW               = 0x31,
  CIRCE_ERR_MOTOR_DISCONNECTED           = 0x32,
  CIRCE_ERR_MOTOR_NO_DATA                = 0x33,
  CIRCE_ERR_MAP_RATE_LOW                 = 0x40,
  CIRCE_ERR_MAP_NO_DATA                  = 0x41,
  CIRCE_ERR_ODOM_RATE_LOW                = 0x42,
  CIRCE_ERR_ODOM_NO_DATA                 = 0x43,
  CIRCE_ERR_TF_MAP_ODOM_RATE_LOW         = 0x44,
  CIRCE_ERR_TF_MAP_ODOM_MISSING          = 0x45,
  CIRCE_ERR_TF_ODOM_BASE_MISSING         = 0x46,
  CIRCE_ERR_TF_SENSOR_MISSING            = 0x47,
  CIRCE_ERR_NAV2_STOPPED                 = 0x50,
  CIRCE_ERR_NAV2_GOAL_ABORTED            = 0x51,
  CIRCE_ERR_NAV2_CONTROLLER_RATE_LOW     = 0x52,
  CIRCE_ERR_NAV2_PLANNER_RATE_LOW        = 0x53,
  CIRCE_ERR_NAV2_LOCAL_COSTMAP_RATE_LOW  = 0x54,
  CIRCE_ERR_NAV2_GLOBAL_COSTMAP_RATE_LOW = 0x55,
  CIRCE_ERR_HOST_POWER_LOW               = 0x60,
  CIRCE_ERR_HOST_USB_POWER_LOW           = 0x61,
  CIRCE_ERR_HOST_HOT                     = 0x62,
  CIRCE_ERR_HOST_OVERHEATING             = 0x63,
  CIRCE_ERR_HOST_RAM_HIGH                = 0x64,
  CIRCE_ERR_HOST_RAM_CRITICAL            = 0x65,
  CIRCE_ERR_HOST_DISK_FULL               = 0x66,
  CIRCE_ERR_HOST_CPU_HIGH                = 0x67,
  CIRCE_ERR_TEENSY_DISCONNECTED          = 0x70,
  CIRCE_ERR_ESTOP_PRESSED                = 0x80,
  CIRCE_ERR_WATCHDOG_TRIPPED             = 0x81,
  CIRCE_ERR_CABLE_LOW                    = 0x90,
  CIRCE_ERR_STEPPER_UNRESPONSIVE         = 0x91,
  CIRCE_ERR_BATTERY_LOW                  = 0xA0,
  CIRCE_ERR_GPS_NO_DATA                  = 0xB0,
  CIRCE_ERR_GPS_LOW_SATELLITES           = 0xB1,
  CIRCE_ERR_ULTRASONIC_NO_DATA           = 0xC0,
  CIRCE_ERR_ULTRASONIC_BAD_READINGS      = 0xC1,
};

// Name for serial debug prints; "UNDEFINED" for a number not in the table.
inline const char *circe_error_name(uint8_t code) {
  switch (code) {
    case 0x00: return "NONE";
    case 0x01: return "CHECK_MISCONFIGURED";
    case 0x02: return "CHECK_READ_FAILED";
    case 0x10: return "LIDAR_CONNECTED";
    case 0x11: return "LIDAR_DISCONNECTED";
    case 0x12: return "LIDAR_RAW_STABLE";
    case 0x13: return "LIDAR_RAW_RATE_LOW";
    case 0x14: return "LIDAR_RAW_NO_DATA";
    case 0x15: return "LIDAR_MASKED_STABLE";
    case 0x16: return "LIDAR_MASKED_RATE_LOW";
    case 0x17: return "LIDAR_MASKED_NO_DATA";
    case 0x18: return "LIDAR_FILTERED_STABLE";
    case 0x19: return "LIDAR_FILTERED_RATE_LOW";
    case 0x1A: return "LIDAR_FILTERED_NO_DATA";
    case 0x20: return "CAMERA_CONNECTED";
    case 0x21: return "CAMERA_DISCONNECTED";
    case 0x22: return "CAMERA_STABLE";
    case 0x23: return "CAMERA_RATE_LOW";
    case 0x24: return "CAMERA_NO_DATA";
    case 0x25: return "IMU_RAW_STABLE";
    case 0x26: return "IMU_RAW_RATE_LOW";
    case 0x27: return "IMU_RAW_NO_DATA";
    case 0x28: return "IMU_FUSED_STABLE";
    case 0x29: return "IMU_FUSED_RATE_LOW";
    case 0x2A: return "IMU_FUSED_NO_DATA";
    case 0x2B: return "IMU_ATTITUDE_STABLE";
    case 0x2C: return "IMU_ATTITUDE_RATE_LOW";
    case 0x2D: return "IMU_ATTITUDE_NO_DATA";
    case 0x30: return "MOTOR_USB_GOOD";
    case 0x31: return "MOTOR_RATE_LOW";
    case 0x32: return "MOTOR_DISCONNECTED";
    case 0x33: return "MOTOR_NO_DATA";
    case 0x40: return "MAP_RATE_LOW";
    case 0x41: return "MAP_NO_DATA";
    case 0x42: return "ODOM_RATE_LOW";
    case 0x43: return "ODOM_NO_DATA";
    case 0x44: return "TF_MAP_ODOM_RATE_LOW";
    case 0x45: return "TF_MAP_ODOM_MISSING";
    case 0x46: return "TF_ODOM_BASE_MISSING";
    case 0x47: return "TF_SENSOR_MISSING";
    case 0x50: return "NAV2_STOPPED";
    case 0x51: return "NAV2_GOAL_ABORTED";
    case 0x52: return "NAV2_CONTROLLER_RATE_LOW";
    case 0x53: return "NAV2_PLANNER_RATE_LOW";
    case 0x54: return "NAV2_LOCAL_COSTMAP_RATE_LOW";
    case 0x55: return "NAV2_GLOBAL_COSTMAP_RATE_LOW";
    case 0x60: return "HOST_POWER_LOW";
    case 0x61: return "HOST_USB_POWER_LOW";
    case 0x62: return "HOST_HOT";
    case 0x63: return "HOST_OVERHEATING";
    case 0x64: return "HOST_RAM_HIGH";
    case 0x65: return "HOST_RAM_CRITICAL";
    case 0x66: return "HOST_DISK_FULL";
    case 0x67: return "HOST_CPU_HIGH";
    case 0x70: return "TEENSY_DISCONNECTED";
    case 0x80: return "ESTOP_PRESSED";
    case 0x81: return "WATCHDOG_TRIPPED";
    case 0x90: return "CABLE_LOW";
    case 0x91: return "STEPPER_UNRESPONSIVE";
    case 0xA0: return "BATTERY_LOW";
    case 0xB0: return "GPS_NO_DATA";
    case 0xB1: return "GPS_LOW_SATELLITES";
    case 0xC0: return "ULTRASONIC_NO_DATA";
    case 0xC1: return "ULTRASONIC_BAD_READINGS";
    default: return "UNDEFINED";
  }
}

// Severity the Pi reports this code at; ERROR for a number not in the table.
inline CirceSeverity circe_error_severity(uint8_t code) {
  switch (code) {
    case 0x00:
    case 0x10:
    case 0x12:
    case 0x15:
    case 0x18:
    case 0x20:
    case 0x22:
    case 0x25:
    case 0x28:
    case 0x2B:
    case 0x30:
      return CIRCE_SEV_OK;
    case 0x02:
    case 0x13:
    case 0x16:
    case 0x19:
    case 0x23:
    case 0x26:
    case 0x29:
    case 0x2C:
    case 0x31:
    case 0x40:
    case 0x42:
    case 0x44:
    case 0x52:
    case 0x53:
    case 0x54:
    case 0x55:
    case 0x61:
    case 0x62:
    case 0x64:
    case 0x67:
    case 0x90:
    case 0xA0:
    case 0xB1:
    case 0xC1:
      return CIRCE_SEV_WARN;
    default: return CIRCE_SEV_ERROR;
  }
}
