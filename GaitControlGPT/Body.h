#pragma once
#include "config.h"
#include "kinematics.h"
#include "leg.h"

//Pose of the robot body
struct Pose {
  float x, y, z;  
  float roll, pitch, yaw; //roll: around x pitch: around y yaw: around z
};

Vec3 legToBody(Vec3 ground, const Leg& leg);
Vec3 bodyOrientation(Vec3 f, const Pose& pose);
Vec3 bodyToLeg(Vec3 f, const Leg& leg);

bool solvePose(const Pose& pose, JointAngles angles[NUM_LEGS]);
bool applyPose(const Pose& pose);

float smallStep(float current, float target, float maxStep);
Pose smoothStep(const Pose& current, const Pose& target);

bool samePose(const Pose& a, const Pose& b);
bool updatePose(Pose& current, const Pose& target);