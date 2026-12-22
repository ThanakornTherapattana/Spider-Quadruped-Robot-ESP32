#pragma once
#include <stdint.h>

struct AttitudeSample {
  uint32_t timeMs;
  const char* mode;  // static mode label
  float rollDeg;
  float pitchDeg;
};

// Single-threaded: called by the control loop and read by the HTTP handler.
void recordAttitude(const AttitudeSample& sample);
uint32_t attitudeSampleCount();
uint32_t attitudeBufferCapacity();
bool readAttitudeSample(uint32_t sequence, AttitudeSample& sample);
