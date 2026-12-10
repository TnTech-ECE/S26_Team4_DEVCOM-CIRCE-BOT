#include "spool.h"

#include <Arduino.h>
#include <QuadEncoder.h>
#include <math.h>

#include "bridge.h"
#include "heartbeat.h"
#include "protocol.h"
#include "stepper.h"

namespace {

// Drum geometry: core 76 mm diameter (measured 2026-11-12), width from spool_drum.stl. Full
// spool (100 m) measured 178 mm across on 2026-11-26; CABLE_DIAMETER_M is fitted to that
// (square packing), not measured on the cable itself.
constexpr float CORE_RADIUS_M = 0.038f;
constexpr float WIDTH_M = 0.154f;
constexpr float CABLE_DIAMETER_M = 0.0056f;  // was 0.006 (gave 188 mm full)
constexpr float FULL_LENGTH_M = 100.0f;
constexpr float MAX_SPOOL_RAD_S = 15.7f;  // drum 150 rpm = motor 600 rpm (8000 steps/s) at 4:1

constexpr float RESERVE_M = 3.0f;      // never pay out the tied-off end
constexpr float OVERSPEED = 1.03f;     // lead the rover slightly to avoid dragging the cable
constexpr float DEADBAND_MPS = 0.02f;
constexpr uint32_t SPEED_TIMEOUT_MS = 300;
constexpr uint32_t STATUS_PERIOD_MS = 200;

// Motor: 17HS19-2004D-E1000 on a TB6600 at 1/4 step (800 pulses/rev, SW1-3 = ON OFF OFF; was 1/16
// = 3200 until 2026-11-12; 1/8 = 1600 tried briefly 2026-11-19). Must match the DIP switches.
// stepper.cpp ACCEL is in steps too.
// Encoder: 1000 PPR, x4 in the ENC module, via AM26C32 -> 74LVC245 to pins 3/4.
constexpr float STEPS_PER_REV = 800.0f;
constexpr float ENC_CPR = 4000.0f;
constexpr float GEAR_RATIO = 4.0f;  // motor revs per drum rev: 4:1 (user, 2026-11-26: 2:1 skipped teeth and
                                    // stalled; was 1.0, then 2.0)
constexpr float RAD_PER_COUNT = 2.0f * static_cast<float>(M_PI) / (ENC_CPR * GEAR_RATIO);
constexpr uint8_t ENC_A_PIN = 3;
constexpr uint8_t ENC_B_PIN = 4;
// 22k pull-ups + hysteresis on A/B (QuadEncoder pin_pus = 1), so an unplugged encoder reads steady
// instead of picking up stepper noise. The 74LVC245 outputs override them.
constexpr uint8_t ENC_PULLUP = 1;
// +1/-1 so that positive = paying out. Check on the rover: the FIRST move of /spool/test must pay
// cable out. If it winds in, flip M1_DIR_SIGN. ENC_SIGN follows, so the loop stays consistent.
// 2026-11-21 on the rover: +1 wound cable IN (a negative raw speed reels out), so it is -1.
// (Briefly +1 on 2026-11-25 by mistake; the user confirmed reeling out is the negative raw direction.)
// /spool/test checks the encoder sense (the bridge logs an ENC_PER_STEP_SIGN error if wrong).
constexpr int32_t M1_DIR_SIGN = -1;
constexpr int32_t M2_DIR_SIGN = 1;
// Raw encoder counts per step, in sign. 2026-11-05 bench: encoder went -4000 while the steps went
// +3200 (one turn at 1/16 step). Change only if the motor or encoder is rewired (also circe_gazebo spool_sim encoder_sign).
constexpr int32_t ENC_PER_STEP_SIGN = -1;
// Makes encoder counts agree with steps. A mismatch makes the PI loop run away and trip a stall.
constexpr int32_t ENC_SIGN = ENC_PER_STEP_SIGN * M1_DIR_SIGN;
// Second TB6600 (STEPPER_AUX, pins 10/11/12). Not fitted: it stays released and gets no pulses.
constexpr bool AUX_FITTED = false;
constexpr uint32_t MEASURE_PERIOD_MS = 50;

// Drum speed loop: feedforward (spool_target_rad_s) + PI. The I term acts on the drum angle error,
// which is the integral of the speed error, read straight from the encoder. Gains are untuned.
constexpr uint32_t CONTROL_PERIOD_US = 1000;
constexpr float REF_ACCEL = 7.0f;        // drum rad/s^2 (28 motor rad/s^2 = 3565 steps/s^2 at 4:1);
                                         // keep REF_ACCEL * GEAR_RATIO below stepper.cpp ACCEL (31 rad/s^2)
constexpr float KP = 0.3f;               // (rad/s) per (rad/s) of speed error
// Was 5.0 until 2026-12-03: the user saw the drum pay out faster than the rover. 2.0 halves how
// hard an angle error (or a dead encoder, which looks like a growing error) pushes the drum.
constexpr float KI = 2.0f;               // (rad/s) per rad of angle error
constexpr float MAX_CORRECTION = 2.0f;   // rad/s
// Stall at TRACK_LIMIT_RAD (was 1.0 until 2026-12-03). Before that, from LAG_WARN_RAD, the drum is
// "lagging" (SPOOL_LAG): the reference stops speeding up so the motor isn't pushed further, and
// cable_mission stops the rover, then resumes it slower (capped at the drum speed that kept up).
// The flag clears below LAG_CLEAR_RAD.
constexpr float TRACK_LIMIT_RAD = 2.0f;  // angle error that counts as a stall
constexpr float LAG_WARN_RAD = 0.5f;
constexpr float LAG_CLEAR_RAD = 0.25f;
// true for the field (set back 2026-11-25). false = no stall trips (bench testing, 2026-11-24): the angle error is held at
// +-TRACK_LIMIT_RAD instead, so the PI correction can't wind up. Set back to true for the field:
// without it a jammed drum or a dead encoder keeps the motor driving at full correction.
constexpr bool STALL_CHECK = true;

// Bench test (MSG_SPOOL_TEST): one motor turn out, then back. Counts steps and ignores the encoder,
// so it can't run away before ENC_SIGN is set, and shows whether encoder and DIP switches agree.
constexpr float TEST_STEPS = STEPS_PER_REV;
constexpr float TEST_RATE = 0.5f * STEPS_PER_REV;        // steps/s, 0.5 rev/s
constexpr float TEST_MIN_RATE = STEPS_PER_REV / 32.0f;   // steps/s
constexpr float TEST_DECEL = 1.25f * STEPS_PER_REV;      // steps/s^2; keep below stepper.cpp ACCEL
constexpr uint32_t TEST_PAUSE_MS = 500;

enum TestPhase : uint8_t { TEST_IDLE, TEST_OUT, TEST_PAUSE, TEST_BACK };

bool g_enabled = false;
float g_speed = 0.0f;
uint32_t g_last_speed_ms = 0;
bool g_speed_seen = false;
uint32_t g_last_status_ms = 0;

QuadEncoder g_enc(1, ENC_A_PIN, ENC_B_PIN, ENC_PULLUP);
int32_t g_enc_last = 0;       // payout sense
bool g_released = true;       // motors limp (e-stop or stall)
bool g_stall = false;         // latched; cleared by SPOOL_CMD enable
bool g_lagging = false;       // |angle error| past LAG_WARN_RAD (until below LAG_CLEAR_RAD)
uint32_t g_control_us = 0;
float g_ref_rad_s = 0.0f;     // target, rate-limited to REF_ACCEL
float g_angle_err = 0.0f;     // integral of (g_ref_rad_s - drum speed), rad
int32_t g_control_counts = 0;  // encoder at the last control tick
int32_t g_measure_counts = 0;
uint32_t g_measure_ms = 0;
float g_measured_rad_s = 0.0f;
TestPhase g_test = TEST_IDLE;
int32_t g_test_start = 0;     // steps_sent() when the test began
uint32_t g_test_pause_ms = 0;

// Resets to full on every boot, and on MSG_SPOOL_SET_FULL (/spool/full true) while disarmed.
float g_cable_on_m = FULL_LENGTH_M;

bool speed_fresh() { return g_speed_seen && millis() - g_last_speed_ms < SPEED_TIMEOUT_MS; }

// Outer radius of a pack holding `length` of cable (square packing).
float pack_radius(float length) {
  return sqrtf(CORE_RADIUS_M * CORE_RADIUS_M +
               length * CABLE_DIAMETER_M * CABLE_DIAMETER_M / (static_cast<float>(M_PI) * WIDTH_M));
}

int32_t enc_counts() { return ENC_SIGN * g_enc.read(); }
int32_t steps_sent() { return M1_DIR_SIGN * stepper_position(STEPPER_SPOOL); }

void read_encoder(uint32_t now) {
  int32_t c = enc_counts();
  if (c != g_enc_last) {
    spool_add_rotation((c - g_enc_last) * RAD_PER_COUNT);
    g_enc_last = c;
  }
  if (now - g_measure_ms >= MEASURE_PERIOD_MS) {
    g_measured_rad_s = (c - g_measure_counts) * RAD_PER_COUNT * 1000.0f / (now - g_measure_ms);
    g_measure_counts = c;
    g_measure_ms = now;
  }
}

// Steps/s toward `goal`, slowing to land on it; 0 once there.
float move_rate(float goal) {
  float left = goal - steps_sent();
  float dist = fabsf(left);
  if (dist <= 1.0f) return 0.0f;
  float v = sqrtf(2.0f * TEST_DECEL * dist);
  if (v > TEST_RATE) v = TEST_RATE;
  if (v < TEST_MIN_RATE) v = TEST_MIN_RATE;
  return left > 0.0f ? v : -v;
}

float test_rate() {
  float r = 0.0f;
  switch (g_test) {
    case TEST_OUT:
      r = move_rate(g_test_start + TEST_STEPS);
      if (r == 0.0f) {
        g_test = TEST_PAUSE;
        g_test_pause_ms = millis();
      }
      break;
    case TEST_PAUSE:
      if (millis() - g_test_pause_ms >= TEST_PAUSE_MS) g_test = TEST_BACK;
      break;
    case TEST_BACK:
      r = move_rate(g_test_start);
      if (r == 0.0f) g_test = TEST_IDLE;
      break;
    default:
      break;
  }
  return r;
}

// Holds at zero speed; goes limp only on a stall. (No e-stop input since 2026-12-03: the
// button cuts the motor controller and the Pi disarms the spool via /odom_watchdog/estop.)
void drive_motors() {
  bool released = g_stall;
  if (released != g_released) {
    g_released = released;
    stepper_enable(STEPPER_SPOOL, !released);
    if (AUX_FITTED) stepper_enable(STEPPER_AUX, !released);
  }

  uint32_t now = micros();
  if (now - g_control_us < CONTROL_PERIOD_US) return;
  float dt = (now - g_control_us) * 1e-6f;
  g_control_us = now;
  if (dt > 0.05f) dt = 0.05f;

  float dw = REF_ACCEL * dt;
  float err = (released ? 0.0f : spool_target_rad_s()) - g_ref_rad_s;
  float step = err > dw ? dw : (err < -dw ? -dw : err);
  // Lagging: the drum can't keep up, so don't ask it to go any faster (only slower) until it has
  // caught up. The Pi slows the rover meanwhile.
  if (g_lagging && fabsf(g_ref_rad_s + step) > fabsf(g_ref_rad_s)) step = 0.0f;
  g_ref_rad_s = released ? 0.0f : g_ref_rad_s + step;

  int32_t moved = g_enc_last - g_control_counts;
  g_control_counts = g_enc_last;

  float command = g_ref_rad_s;
  if (!released && spool_may_run()) {
    g_angle_err += g_ref_rad_s * dt - moved * RAD_PER_COUNT;
    const float lag = fabsf(g_angle_err);
    if (lag > LAG_WARN_RAD) {
      g_lagging = true;
    } else if (lag < LAG_CLEAR_RAD) {
      g_lagging = false;
    }
    if (fabsf(g_angle_err) > TRACK_LIMIT_RAD) {
      if (STALL_CHECK) {
        g_stall = true;
        g_enabled = false;
      } else {
        g_angle_err = copysignf(TRACK_LIMIT_RAD, g_angle_err);
      }
    }
    float correction = KP * (g_ref_rad_s - g_measured_rad_s) + KI * g_angle_err;
    if (correction > MAX_CORRECTION) correction = MAX_CORRECTION;
    if (correction < -MAX_CORRECTION) correction = -MAX_CORRECTION;
    command += correction;
  } else {
    // Interlocked: feedforward only (ramping to 0); restart from wherever the drum is.
    g_angle_err = 0.0f;
    g_lagging = false;
  }

  float rate = command * GEAR_RATIO / (2.0f * static_cast<float>(M_PI)) * STEPS_PER_REV;
  if (g_test != TEST_IDLE) {
    if (released || g_enabled || !heartbeat_pi_alive()) {
      g_test = TEST_IDLE;
    } else {
      rate = test_rate();
    }
  }
  stepper_set_rate(STEPPER_SPOOL, M1_DIR_SIGN * rate);
  if (AUX_FITTED) stepper_set_rate(STEPPER_AUX, M2_DIR_SIGN * rate);
}

}  // namespace

void spool_begin() {
  g_enc.setInitConfig();
  g_enc.EncConfig.filterCount = 3;          // 6 agreeing samples
  g_enc.EncConfig.filterSamplePeriod = 25;  // x 6.7 ns = ~1 us total delay
  g_enc.init();
  g_enc_last = g_measure_counts = enc_counts();
  g_measure_ms = millis();
  g_control_counts = g_enc_last;
  g_control_us = micros();
}

void spool_update() {
  // Latched off; the Pi must re-send SPOOL_CMD.
  if (!heartbeat_pi_alive()) g_enabled = false;

  uint32_t now = millis();
  read_encoder(now);
  drive_motors();

  if (now - g_last_status_ms >= STATUS_PERIOD_MS) {
    g_last_status_ms = now;
    SpoolStatus m;
    m.cable_on_m = g_cable_on_m;
    m.radius_m = spool_radius_m();
    m.target_rad_s = spool_target_rad_s();
    m.measured_rad_s = g_measured_rad_s;
    m.encoder_counts = g_enc_last;
    m.flags = spool_flags();
    bridge_send(MSG_SPOOL_STATUS, &m, sizeof(m));
  }
}

void spool_handle(uint8_t msg_id, const uint8_t *payload, size_t len) {
  switch (msg_id) {
    case MSG_SPOOL_CMD: {
      SpoolCmd m;
      if (bridge_unpack(payload, len, m)) {
        g_enabled = m.enable != 0;
        if (g_enabled) g_stall = false;
      }
      break;
    }
    case MSG_ODOM_SPEED: {
      OdomSpeed m;
      if (bridge_unpack(payload, len, m)) {
        g_speed = m.linear_x;
        g_last_speed_ms = millis();
        g_speed_seen = true;
      }
      break;
    }
    case MSG_SPOOL_SET_FULL:
      // Cable count back to FULL_LENGTH_M (re-spooled, or bench testing). Only while disarmed and
      // still, so a running mission's count can't jump; the Pi sees it in the next SPOOL_STATUS.
      if (len == 0 && !g_enabled && g_test == TEST_IDLE && g_ref_rad_s == 0.0f) {
        g_cable_on_m = FULL_LENGTH_M;
      }
      break;
    case MSG_SPOOL_TEST:
      if (len == 0 && g_test == TEST_IDLE && !g_enabled && g_ref_rad_s == 0.0f && !g_stall &&
          heartbeat_pi_alive()) {
        g_test = TEST_OUT;
        g_test_start = steps_sent();
      }
      break;
    default:
      break;
  }
}

bool spool_enabled() { return g_enabled; }

float spool_speed() { return speed_fresh() ? g_speed : 0.0f; }

bool spool_may_run() {
  return g_enabled && heartbeat_pi_alive() && speed_fresh();
}

float spool_measured_rad_s() { return g_measured_rad_s; }

float spool_cable_on_m() { return g_cable_on_m; }

float spool_radius_m() {
  float r = pack_radius(g_cable_on_m) - CABLE_DIAMETER_M / 2;
  float innermost = CORE_RADIUS_M + CABLE_DIAMETER_M / 2;
  return r > innermost ? r : innermost;
}

uint8_t spool_flags() {
  uint8_t f = 0;
  if (spool_may_run()) f |= SPOOL_RUN;
  if (g_cable_on_m <= RESERVE_M) f |= SPOOL_AT_RESERVE;
  if (g_cable_on_m >= FULL_LENGTH_M) f |= SPOOL_FULL;
  float v = spool_speed();
  if (fabsf(v) * OVERSPEED / spool_radius_m() > MAX_SPOOL_RAD_S) f |= SPOOL_SATURATED;
  if (g_stall) f |= SPOOL_STALL;
  if (g_lagging) f |= SPOOL_LAG;
  if (g_test != TEST_IDLE) f |= SPOOL_TEST;
  return f;
}

float spool_target_rad_s() {
  if (!spool_may_run()) return 0.0f;
  float v = spool_speed();
  if (fabsf(v) < DEADBAND_MPS) return 0.0f;
  if (v > 0 && g_cable_on_m <= RESERVE_M) return 0.0f;
  if (v < 0 && g_cable_on_m >= FULL_LENGTH_M) return 0.0f;
  float w = v * OVERSPEED / spool_radius_m();
  if (w > MAX_SPOOL_RAD_S) w = MAX_SPOOL_RAD_S;
  if (w < -MAX_SPOOL_RAD_S) w = -MAX_SPOOL_RAD_S;
  return w;
}

void spool_add_rotation(float delta_rad) {
  g_cable_on_m -= spool_radius_m() * delta_rad;
  if (g_cable_on_m < 0.0f) g_cable_on_m = 0.0f;
  if (g_cable_on_m > FULL_LENGTH_M) g_cable_on_m = FULL_LENGTH_M;
}
