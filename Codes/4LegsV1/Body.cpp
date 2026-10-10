#include "Body.h"


//euler rotation matrix roll pitch yaw rotation
Vec3 bodyRotation(const Pose& pose, const Leg& leg, Vec3 ground){
  Vec3 p = {  ground.x + leg.hipX,
              ground.y + leg.hipY,
              ground.z};
  p = rotateX(p, -pose.roll);
  p = rotateY(p, -pose.pitch);
  p = rotateZ(p, -pose.yaw);
  return p;
}

//transform the leg to body R * P + O
Vec3 legToBody(const Leg& leg, Vec3 bodyRotatedPoint){
  Vec3 p = rotateZ(bodyRotatedPoint, leg.mountAngle);
  p.x -= leg.hipX;
  p.y -= leg.hipY;
  return p;
}

bool solvePose(const Pose& pose, JointAngles angles[NUM_LEGS]) {
  Vec3 ground = {STAND_X, STAND_Y, STAND_Z};

  for (int i = 0; i < NUM_LEGS; i++) {
    const Leg& leg = legs[i];

    // 1. foot, leg frame -> body frame (rotate by mount, add hip position)
    Vec3 f = rotateZ(ground, leg.mountAngle);
    f.x += leg.hipX;
    f.y += leg.hipY;

    // 2. inverse body pose: remove translation, then undo yaw, pitch, roll
    f.x -= pose.x;  f.y -= pose.y;  f.z -= pose.z;
    f = rotateZ(f, -pose.yaw);
    f = rotateY(f, -pose.pitch);
    f = rotateX(f, -pose.roll);

    // 3. body frame -> leg frame
    f.x -= leg.hipX;
    f.y -= leg.hipY;
    f = rotateZ(f, -leg.mountAngle);

    if (!solveIK(f, angles[i])) return false;
  }
  return true;
}

bool applyPose(const Pose& pose) {
  JointAngles angles[NUM_LEGS];
  if (!solvePose(pose, angles)) return false;

  // Only write to the servos once every leg has a valid answer
  for (uint8_t i = 0; i < NUM_LEGS; i++) {
    writeLeg(legs[i], angles[i]);
  }
  return true;
}