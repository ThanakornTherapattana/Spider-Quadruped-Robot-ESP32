#include "imu.h"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>


Adafruit_MPU6050 mpu;

float rateX, rateY, rateZ;
float accX, accY, accZ;
float angleX, angleY, angleYGyro, angleXGyro;

float KalmanAngleX = 0, KalmanUncertaintyAngleX = 2 * 2;
float KalmanAngleY = 0, KalmanUncertaintyAngleY = 2 * 2;

float biasX = 0, biasY = 0, biasZ = 0;


void kalman_1d(float& state, float& uncertainty, float rate, float measurement) {
  state += 0.015f * rate;
  uncertainty += 0.015f * 0.015f * 4 * 4;

  float gain = uncertainty / (uncertainty + 3 * 3);

  state += gain * (measurement - state);
  uncertainty = (1 - gain) * uncertainty;
}

bool gyro_signals(){
  sensors_event_t a, g, temp;
  if (!mpu.getEvent(&a, &g, &temp)) return false;
  rateX = -(g.gyro.x*RAD_TO_DEG-biasX);
  rateY = -(g.gyro.y*RAD_TO_DEG-biasY);
  rateZ = g.gyro.z*RAD_TO_DEG-biasZ;

  accX = -(a.acceleration.x)/10;
  accY = -(a.acceleration.y)/10;
  accZ = (a.acceleration.z)/10;

  angleX = atan2(accY,accZ)* RAD_TO_DEG - ROLL_BIAS;
  angleY = atan2(-accX,accZ)* RAD_TO_DEG - PITCH_BIAS;
  return isfinite(angleX) && isfinite(angleY) && isfinite(rateX) && isfinite(rateY);
}

bool sampleAttitude(){
  if (!gyro_signals()) return false;
  kalman_1d(KalmanAngleX, KalmanUncertaintyAngleX, rateX, angleX);
  kalman_1d(KalmanAngleY, KalmanUncertaintyAngleY, rateY, angleY);

  return true;
}

void bodyBalance(Pose& current, Pose& target){
  float roll_error = KalmanAngleX;
  float pitch_error = KalmanAngleY;
  float roll_rate = rateX;
  float pitch_rate = rateY;

  //give it a minimum value
  if(abs(roll_error)<MIN_TILT){
    roll_error = 0;
  }
  if(abs(pitch_error)<MIN_TILT){
    pitch_error = 0;
  }
  float roll = current.roll - KP_BALANCE*roll_error - KD_BALANCE*roll_rate;
  float pitch = current.pitch - KP_BALANCE*pitch_error - KD_BALANCE*pitch_rate;

  target.roll   = constrain(roll, -MAX_TILT, MAX_TILT);
  target.pitch  = constrain(pitch, -MAX_TILT, MAX_TILT);


}

void calibrateGyro() {            // call in setup(), robot standing still
  const int N = 500;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    biasX += g.gyro.x * RAD_TO_DEG;
    biasY += g.gyro.y * RAD_TO_DEG;
    biasZ += g.gyro.z * RAD_TO_DEG;
    delay(3);
  }
  biasX /= N; biasY /= N; biasZ /= N;
}

bool initMPU(){
  if (!mpu.begin(0x68)) return false;
  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_10_HZ);
  calibrateGyro();
  return true;
}
