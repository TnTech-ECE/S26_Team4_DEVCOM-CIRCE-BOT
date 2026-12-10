// What spool_sim drives in place of the Teensy: clock, step timer ISR, encoder, e-stop,
// Pi heartbeat and the USB link. Read/written by spool_sim.cpp, used by firmware_hal.cpp.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <functional>

namespace firmware_sim
{

extern uint64_t now_us;                 // firmware clock: millis()/micros()
extern void (*timer_isr)();             // set by IntervalTimer::begin()
extern float timer_period_us;
extern int32_t encoder_count;           // QuadEncoder::read()

// bridge_send(): frames the firmware would send to the Pi.
extern std::function<void(uint8_t msg_id, const void * payload, size_t len)> on_send;

}  // namespace firmware_sim
