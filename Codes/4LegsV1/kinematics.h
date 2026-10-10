#pragma once
#include <Arduino.h>


// A point or direction in 3D space (mm).
struct Vec3 {
  float x, y, z;
};

// The three servo angles of one leg (degrees).
struct JointAngles {
  float coxa, femur, tibia;
};

// Rotate a point around one axis
Vec3 rotateX(Vec3 v, float degrees);
Vec3 rotateY(Vec3 v, float degrees);
Vec3 rotateZ(Vec3 v, float degrees);


// Inverse kinematics for ONE leg.
bool solveIK(const Vec3& foot, JointAngles& out);