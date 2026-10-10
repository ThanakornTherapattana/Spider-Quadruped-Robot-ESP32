#pragma once
#include <Arduino.h>

// =====================================================================
//  Robot settings. Lengths are in millimetres, angles in degrees.
// =====================================================================

const uint8_t NUM_LEGS = 4;

// ---- Leg link lengths ------------------------------------------------
const float COXA_LEN     = 41.5;
const float FEMUR_LEN    = 95.0;
const float TIBIA_LEN    = 150.0;
const float TIBIA_OFFSET = 14.8;    // tibia angle offset

// ---- Servo angle limits ------------------------------------------------
const float COXA_MIN_DEG  = 0,  COXA_MAX_DEG  = 180;
const float FEMUR_MIN_DEG = 0,  FEMUR_MAX_DEG = 180;
const float TIBIA_MIN_DEG = 0,  TIBIA_MAX_DEG = 135;

// ---- Body dimensions -------------------------------------------------
const float HIP_OFFSET = 82.6;

// ---- Stand pose ------------------------------------------------------
// Where each foot sits in ITS OWN LEG FRAME when the body is level.
const float STAND_X = 150;
const float STAND_Y = 0;
const float STAND_Z = -100;

// ---- Servo drivers ---------------------------------------------------
const int SERVOMIN   = 130;
const int SERVOMAX   = 580;
const int SERVO_FREQ = 50;

// ---- Timing and smoothing --------------------------------------------
// The body moves toward a requested pose a little each tick, so it never jumps.
const uint16_t TICK_MS = 15;
const float MAX_MOVE_PER_TICK_MM  = 1.0;    // 1 mm / 15 ms  = about 67 mm/s
const float MAX_TURN_PER_TICK_DEG = 0.5;    // 0.5 deg / 15 ms = about 33 deg/s
