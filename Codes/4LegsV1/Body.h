#pragma once
#include "config.h"
#include "kinematics.h"
#include "leg.h"

//Pose of the robot body
struct Pose {
  float x, y, z;  
  float roll, pitch, yaw; //roll: around x pitch: around y yaw: around z
};
Vec3 bodyRotation(const Pose& pose, const Leg& leg, Vec3 ground);
Vec3 legToBody(const Leg& leg, Vec3 point);

bool solvePose(const Pose& pose, JointAngles angles[NUM_LEGS]);
bool applyPose(const Pose& pose);