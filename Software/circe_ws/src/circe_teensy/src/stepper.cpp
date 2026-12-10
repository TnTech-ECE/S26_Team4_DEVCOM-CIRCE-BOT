#include "stepper.h"

#include <Arduino.h>
#include <math.h>

namespace {

// Teensy -> 74HCT245 -> TB6600 PUL+/DIR+/ENA+, with PUL-/DIR-/ENA- to GND: HIGH = opto on.
struct Pins {
  uint8_t pul, dir, ena;
};
// Spool: PUL 9, DIR 6, ENA 23 (ENA moved from pin 5 on 2026-11-23).
constexpr Pins PINS[STEPPER_COUNT] = {{9, 6, 23}, {10, 11, 12}};
constexpr uint8_t PUL_ACTIVE = HIGH;
constexpr uint8_t PUL_IDLE = LOW;
constexpr uint8_t ENA_RELEASE = HIGH;  // TB6600: ENA opto on = motor released
constexpr uint8_t ENA_HOLD = LOW;

// PUL is high for one tick (10 us; TB6600 needs >= 2.5 us). A DIR change takes a tick of its own,
// so DIR leads the next pulse by >= 10 us (TB6600 needs >= 5 us).
// 100 kHz since 2026-11-26 (was 50 kHz): at 4:1 the motor needs up to 8000 steps/s, where 50 kHz
// left only ~6 ticks per step (pulse spacing jitter up to 16%).
constexpr uint32_t TICK_HZ = 100000;
// Below TICK_HZ / 2 so the accumulator never wraps on two ticks in a row.
constexpr float MAX_RATE = 20000.0f;
// 5 rev/s^2 (31 rad/s^2) at 1/4 step, 800 steps/rev. Scale with spool.cpp STEPS_PER_REV.
constexpr float ACCEL = 4000.0f;  // steps/s^2
constexpr float MAX_DT_S = 0.05f;

struct Channel {
  // Written by stepper_update() with interrupts off, read by the ISR.
  volatile uint32_t inc;
  volatile bool forward;
  // ISR only.
  uint32_t acc;
  bool dir_out;
  bool pul_high;
  volatile int32_t position;
  // loop() only.
  bool enabled;
  float target;
  float rate;
};

IntervalTimer g_timer;
Channel g_ch[STEPPER_COUNT];
uint32_t g_last_us = 0;

// DDS: each accumulator wrap is one step.
void on_tick() {
  for (uint8_t i = 0; i < STEPPER_COUNT; i++) {
    Channel &c = g_ch[i];
    const Pins &p = PINS[i];
    if (c.pul_high) {
      digitalWriteFast(p.pul, PUL_IDLE);
      c.pul_high = false;
    }
    if (c.forward != c.dir_out) {
      c.dir_out = c.forward;
      digitalWriteFast(p.dir, c.dir_out ? HIGH : LOW);
      continue;
    }
    uint32_t prev = c.acc;
    c.acc += c.inc;
    if (c.acc < prev) {
      digitalWriteFast(p.pul, PUL_ACTIVE);
      c.pul_high = true;
      c.position += c.dir_out ? 1 : -1;
    }
  }
}

void apply(Channel &c) {
  uint32_t inc = static_cast<uint32_t>(fabsf(c.rate) * (4294967296.0f / TICK_HZ));
  noInterrupts();
  c.inc = inc;
  if (c.rate != 0.0f) c.forward = c.rate > 0.0f;
  interrupts();
}

}  // namespace

void stepper_begin() {
  for (uint8_t i = 0; i < STEPPER_COUNT; i++) {
    pinMode(PINS[i].pul, OUTPUT);
    pinMode(PINS[i].dir, OUTPUT);
    pinMode(PINS[i].ena, OUTPUT);
    digitalWriteFast(PINS[i].pul, PUL_IDLE);
    digitalWriteFast(PINS[i].dir, HIGH);
    digitalWriteFast(PINS[i].ena, ENA_RELEASE);
    g_ch[i].forward = g_ch[i].dir_out = true;
  }
  g_last_us = micros();
  g_timer.priority(48);  // ahead of USB serial
  g_timer.begin(on_tick, 1000000.0f / TICK_HZ);
}

void stepper_update() {
  uint32_t now = micros();
  float dt = (now - g_last_us) * 1e-6f;
  g_last_us = now;
  if (dt > MAX_DT_S) dt = MAX_DT_S;
  float dv = ACCEL * dt;
  for (Channel &c : g_ch) {
    float err = c.target - c.rate;
    if (err == 0.0f) continue;
    c.rate += err > dv ? dv : (err < -dv ? -dv : err);
    apply(c);
  }
}

void stepper_set_rate(uint8_t ch, float steps_per_s) {
  if (ch >= STEPPER_COUNT) return;
  if (steps_per_s > MAX_RATE) steps_per_s = MAX_RATE;
  if (steps_per_s < -MAX_RATE) steps_per_s = -MAX_RATE;
  g_ch[ch].target = g_ch[ch].enabled ? steps_per_s : 0.0f;
}

void stepper_enable(uint8_t ch, bool on) {
  if (ch >= STEPPER_COUNT) return;
  Channel &c = g_ch[ch];
  if (on == c.enabled) return;
  c.enabled = on;
  if (!on) {
    c.target = c.rate = 0.0f;
    apply(c);
  }
  digitalWriteFast(PINS[ch].ena, on ? ENA_HOLD : ENA_RELEASE);
}

int32_t stepper_position(uint8_t ch) { return ch < STEPPER_COUNT ? g_ch[ch].position : 0; }
