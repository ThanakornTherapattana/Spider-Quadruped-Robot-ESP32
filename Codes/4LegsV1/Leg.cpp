#include <Wire.h>
#include "Leg.h"

Adafruit_PWMServoDriver pwm1(0x40);
Adafruit_PWMServoDriver pwm2(0x41);

//============================================
//Body frame
// x forward y left z up
//Leg frame
// x strecth out y side way z up
//============================================

Leg legs[NUM_LEGS] = {
//driver  coxa femur tibia  mount     hipX          hipY
  { &pwm1,  13, 14, 15,   -45.0f,  +HIP_OFFSET, -HIP_OFFSET},  // FR
  { &pwm2,   0,  1,  2,    45.0f,  +HIP_OFFSET, +HIP_OFFSET},  // FL
  { &pwm1,   0,  1,  2,  -135.0f,  -HIP_OFFSET, -HIP_OFFSET},  // BR
  { &pwm2,  13, 14, 15,   135.0f,  -HIP_OFFSET, +HIP_OFFSET},  // BL
};

void initLegs() {
  pwm1.begin();
  pwm1.setPWMFreq(SERVO_FREQ);
  pwm2.begin();
  pwm2.setPWMFreq(SERVO_FREQ);
  Wire.setClock(400000);   // faster I2C so all 12 servos can update every tick
}


//write single leg
static int angleToPulse(float angle) {
  float pulse = SERVOMIN + angle * (SERVOMAX - SERVOMIN) / 180.0f;
  return constrain((int)(pulse + 0.5f), SERVOMIN, SERVOMAX);
}

void writeLeg(const Leg& leg, const JointAngles& angles) {
  leg.driver->setPWM(leg.coxaCh,  0, angleToPulse(angles.coxa));
  leg.driver->setPWM(leg.femurCh, 0, angleToPulse(angles.femur));
  leg.driver->setPWM(leg.tibiaCh, 0, angleToPulse(angles.tibia));
}

