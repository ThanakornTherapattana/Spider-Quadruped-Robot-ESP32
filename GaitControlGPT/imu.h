#pragma once
#include "config.h"
#include "Body.h"
#include <math.h>
#include <Arduino.h>

extern float rateX, rateY, rateZ;
extern float accX, accY, accZ;
extern float angleX, angleY, angleYGyro, angleXGyro;

extern float KalmanAngleX, KalmanUncertaintyAngleX;
extern float KalmanAngleY, KalmanUncertaintyAngleY;

void kalman_1d(float& state, float& uncertainty, float rate, float measurement);
bool gyro_signals();
bool sampleAttitude();
void bodyBalance(Pose& current, Pose& target);
bool initMPU();