// Host stand-in for the Teensy QuadEncoder library: read() returns spool_sim's simulated count.
#pragma once

#include <stdint.h>

class QuadEncoder {
public:
  struct Config {
    uint32_t filterCount;
    uint32_t filterSamplePeriod;
  };
  Config EncConfig{};

  QuadEncoder(uint8_t, uint8_t, uint8_t, uint8_t = 0) {}
  void setInitConfig() {}
  void init() {}
  int32_t read();
};
