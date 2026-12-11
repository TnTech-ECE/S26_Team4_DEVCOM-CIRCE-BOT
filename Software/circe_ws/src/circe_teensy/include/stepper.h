// Two TB6600 step/dir/enable outputs. Pulses come from a 100 kHz timer interrupt, so a slow
// loop() cannot stall the motors. Rates are signed steps/s, ramped at a fixed acceleration.
#pragma once

#include <stdint.h>

enum StepperChannel : uint8_t {
  STEPPER_SPOOL = 0,  // has the encoder (spool.cpp)
  STEPPER_AUX = 1,    // no encoder; runs at the spool's speed
  STEPPER_COUNT = 2,
};

void stepper_begin();  // starts released
void stepper_update();
void stepper_set_rate(uint8_t ch, float steps_per_s);
void stepper_enable(uint8_t ch, bool on);  // off = TB6600 ENA asserted, motor limp, rate zeroed
int32_t stepper_position(uint8_t ch);      // steps sent since boot, signed
