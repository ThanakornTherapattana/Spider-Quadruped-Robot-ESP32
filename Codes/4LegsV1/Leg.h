#pragma once
#include <Adafruit_PWMServoDriver.h>
#include "Config.h"
#include "Kinematics.h"

struct Leg {
  Adafruit_PWMServoDriver* driver;   // which PCA9685 board
  uint8_t coxaCh, femurCh, tibiaCh;  // channels on that board
  float mountAngle;                  // direction the leg points out of the body,
  float hipX, hipY;                  // where the coxa axis is in the body frame (mm)
};

extern Leg legs[NUM_LEGS];

// Start the servo drivers.
void initLegs();

// Send three joint angles to one leg's servos.
void writeLeg(const Leg& leg, const JointAngles& angles);


