#include "Telemetry.h"

namespace {
constexpr uint32_t CAPACITY = 1024;
AttitudeSample history[CAPACITY];
uint32_t count = 0;
}

void recordAttitude(const AttitudeSample& sample) {
  history[count % CAPACITY] = sample;
  ++count;
}

uint32_t attitudeSampleCount() { return count; }
uint32_t attitudeBufferCapacity() { return CAPACITY; }

bool readAttitudeSample(uint32_t sequence, AttitudeSample& sample) {
  if (sequence >= count || count - sequence > CAPACITY) return false;
  sample = history[sequence % CAPACITY];
  return true;
}
