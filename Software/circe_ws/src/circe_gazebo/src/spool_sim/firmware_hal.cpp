// Implementations behind shim/Arduino.h, shim/QuadEncoder.h and the circe_teensy modules
// spool.cpp calls but spool_sim doesn't compile (heartbeat, bridge). The firmware has no
// e-stop since 2026-12-03.
#include "firmware_hal.hpp"

#include <Arduino.h>
#include <QuadEncoder.h>

#include "bridge.h"
#include "heartbeat.h"

namespace firmware_sim
{

uint64_t now_us = 0;
void (*timer_isr)() = nullptr;
float timer_period_us = 0.0f;
int32_t encoder_count = 0;
std::function<void(uint8_t, const void *, size_t)> on_send;

}  // namespace firmware_sim

uint32_t millis() {return static_cast<uint32_t>(firmware_sim::now_us / 1000);}
uint32_t micros() {return static_cast<uint32_t>(firmware_sim::now_us);}

bool IntervalTimer::begin(void (*isr)(), float period_us)
{
  firmware_sim::timer_isr = isr;
  firmware_sim::timer_period_us = period_us;
  return true;
}

int32_t QuadEncoder::read() {return firmware_sim::encoder_count;}

// spool_sim is the Pi side, so the Pi is always alive.
bool heartbeat_pi_alive() {return true;}

bool bridge_send(uint8_t msg_id, const void * payload, size_t len)
{
  if (firmware_sim::on_send) {
    firmware_sim::on_send(msg_id, payload, len);
  }
  return true;
}
