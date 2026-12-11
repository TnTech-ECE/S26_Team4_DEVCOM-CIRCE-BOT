// Host stand-in for the Teensy core: only what circe_teensy's spool.cpp and stepper.cpp use.
// Time and the step timer are driven by spool_sim (firmware_hal.cpp); pins do nothing.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

constexpr uint8_t LOW = 0;
constexpr uint8_t HIGH = 1;
constexpr uint8_t OUTPUT = 1;

uint32_t millis();
uint32_t micros();

inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWriteFast(uint8_t, uint8_t) {}
inline void noInterrupts() {}
inline void interrupts() {}

// begin() hands the ISR to spool_sim, which calls it at the requested period of sim time.
class IntervalTimer {
public:
  void priority(uint8_t) {}
  bool begin(void (*isr)(), float period_us);
};
