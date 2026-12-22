#include "config.h"
#include "Gait.h"
#include "imu.h"
#include "WebControl.h"
#include "Battery.h"
#include "Telemetry.h"

uint32_t lastTick = 0;
bool gaitEnabled = false;
bool imuAvailable = false;
ControlMode activeMode = ControlMode::Walk;

// Body pose: x, y, z (mm), then roll, pitch, yaw (degrees).
const Pose START_POSE = {0, 0, -60, 0, 0, 0};
const Pose NEUTRAL    = {0, 0,   0, 0, 0, 0};
Pose currentPose = START_POSE;
Pose targetPose = NEUTRAL;



void setup() {
  Serial.begin(115200);
  initBattery();
  if (!beginWebControl(WIFI_NAME, PASS_WORD)) return;

  initLegs();
  delay(100);
  if (!applyPose(currentPose)) {
    Serial.println("Startup pose rejected");
    return;
  }
  delay(500);

  while (!samePose(currentPose, targetPose)) {
    if (!updatePose(currentPose, targetPose)) {
      Serial.println("Pose rejected in setup");
      return;
    }
    delay(TICK_MS);
  }
  delay(100);
  imuAvailable = initMPU();
  if (!imuAvailable) Serial.println("Auto balance unavailable: MPU6050 missing");
  gaitEnabled = true;
  lastTick = millis();
}

// Only one controller writes servos per tick. Finish the old motion before handoff.
bool updateRobot(const ControlInput& input) {
  if (input.mode != activeMode) {
    if (activeMode == ControlMode::Walk) {
      setWalkMotion(0, 0, 0);
      if (!gaitAtRest()) return updateGait();
    } else if (!samePose(currentPose, NEUTRAL)) {
      return updatePose(currentPose, NEUTRAL);
    }
    activeMode = input.mode;
  }

  if (activeMode == ControlMode::Walk) {
    setWalkMotion(input.forward, input.left, input.yaw);
    return updateGait();
  }
  targetPose = NEUTRAL;
  if (activeMode == ControlMode::Balance) {
    bodyBalance(currentPose, targetPose);
  } else {
    const float travelMm = 15;
    const float tiltDegrees = 8;
    targetPose = {input.forward * travelMm, input.left * travelMm, input.up * travelMm,
                  input.roll * tiltDegrees, input.pitch * tiltDegrees, input.yaw * tiltDegrees};
  }
  return updatePose(currentPose, targetPose);
}

const char* telemetryMode() {
  if (!gaitEnabled) return "fault";
  if (activeMode == ControlMode::Balance) return "balance";
  if (activeMode == ControlMode::Body) return "body";
  return gaitAtRest() ? "standing" : "walking";
}

void loop() {
  const ControlInput input = updateWebControl(gaitEnabled, imuAvailable);

  const uint32_t now = millis();
  if (now - lastTick >= TICK_MS) {
    lastTick = now;

    // Timestamp and label the measurement before issuing this tick's motion.
    const bool freshAttitude = imuAvailable && sampleAttitude();
    if (freshAttitude) {
      recordAttitude({now, telemetryMode(), KalmanAngleX, KalmanAngleY});
    }
    getBatteryLevel();

    if (!freshAttitude && input.mode == ControlMode::Balance) return;
    if (gaitEnabled && !updateRobot(input)) {
      gaitEnabled = false;
      Serial.println("Gait stopped: IK target rejected");
    }
  }
}
