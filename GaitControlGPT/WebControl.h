#pragma once
#include "Battery.h"
enum class ControlMode { Walk, Body, Balance };

// Body axes: +forward, +left, +up. Orientation inputs are signed fractions.
struct ControlInput {
  ControlMode mode = ControlMode::Walk;
  float forward = 0, left = 0, up = 0;
  float roll = 0, pitch = 0, yaw = 0;
};

bool beginWebControl(const char* networkName, const char* password);
// A lost controller returns to a centered Walk command.
ControlInput updateWebControl(bool enabled, bool imuAvailable);
