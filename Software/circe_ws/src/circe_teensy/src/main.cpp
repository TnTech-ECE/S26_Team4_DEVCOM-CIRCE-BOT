// CIRCE Teensy 4.0 I/O board: wires the modules together. Nothing in loop() may block.
//
// ROVER FIELD BUILD (2026-11-21): bridge, heartbeat, LED, spool + stepper (ONE TB6600, the
// spool motor; AUX_FITTED = false in src/spool.cpp), ultrasonics, GPS and both BMSs (Serial1 /
// Serial2, through the digital isolators; include/bms.h). A module whose sensor is unplugged still
// runs and reports TIMEOUT / NO_DATA, so its topic keeps publishing. The spool encoder may be
// unplugged while the spool is idle. Armed without it, the spool latches a stall.
// Off in this build:
//   - E-stop: removed from the firmware 2026-12-03 (estop.cpp/.h deleted, MSG_ESTOP 0x40 and
//     MSG_ESTOP_RESET 0x12 retired). The e-stop button cuts the motor controller; the Pi sees it
//     as /odometry/wheels going silent and odom_watchdog publishes /odom_watchdog/estop. The
//     spool stops on /spool/cmd false (cable_mission listens to that e-stop), Pi heartbeat
//     loss, stale odometry, or a stall.
#include <Arduino.h>

#include "bms.h"
#include "bridge.h"
#include "gps.h"
#include "heartbeat.h"
#include "spool.h"
#include "stepper.h"
#include "status_led.h"
#include "ultrasonic.h"

static void on_message(uint8_t msg_id, const uint8_t *payload, size_t len) {
  heartbeat_handle(msg_id, payload, len);
  spool_handle(msg_id, payload, len);
}

void setup() {
  led_begin();
  bridge_begin();
  bridge_on_message(on_message);
  ultrasonic_begin();
  gps_begin();
  bms_begin();
  stepper_begin();
  spool_begin();
}

void loop() {
  bridge_poll();
  heartbeat_update();
  spool_update();
  stepper_update();
  ultrasonic_update();
  gps_update();
  bms_update();
  led_update();
}
