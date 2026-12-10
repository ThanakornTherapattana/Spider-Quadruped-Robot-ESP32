#include "Body.h"


// 1. foot, leg frame -> body frame (rotate by mount, add hip position)
Vec3 legToBody(Vec3 ground, const Leg& leg){
  Vec3 f = rotateZ(ground, leg.mountAngle);
    f.x += leg.hipX;
    f.y += leg.hipY;
  return f;
}

// 2. inverse body pose: remove translation, then undo yaw, pitch, roll
Vec3 bodyOrientation(Vec3 f, const Pose& pose){
  f.x -= pose.x;  f.y -= pose.y;  f.z -= pose.z;
  f = rotateZ(f, -pose.yaw);
  f = rotateY(f, -pose.pitch);
  f = rotateX(f, -pose.roll);
  return f;
}

// 3. body frame -> leg frame
Vec3 bodyToLeg(Vec3 f, const Leg& leg){
  f.x -= leg.hipX;
  f.y -= leg.hipY;
  f = rotateZ(f, -leg.mountAngle);
  return f;
}

//get all coordinate for the legs
bool solvePose(const Pose& pose, JointAngles angles[NUM_LEGS]) {
  Vec3 ground = {STAND_X, STAND_Y, STAND_Z};

  for (int i = 0; i < NUM_LEGS; i++) {

    Vec3 f = legToBody(ground, legs[i]);
    f = bodyOrientation(f, pose);
    f = bodyToLeg(f, legs[i]);

    if (!solveIK(f, angles[i])) return false;
  }
  return true;
}

//use the calculated coordinate to control each leg.
bool applyPose(const Pose& pose) {
  JointAngles angles[NUM_LEGS];
  if (!solvePose(pose, angles)) return false;

  // Only write to the servos once every leg has a valid answer
  for (uint8_t i = 0; i < NUM_LEGS; i++) {
    writeLeg(legs[i], angles[i]);
  }
  return true;
}

float smallStep(float current, float target, float maxStep){
  float distance = target - current;
  if (distance > maxStep)   return current + maxStep; //distance to target is more than max
  if ( distance < -maxStep) return current - maxStep;//more than max in negative direction
  return target; //distance is less than max
  
}

Pose smoothStep(const Pose& current, const Pose& target){
  Pose next;
  next.x      = smallStep(current.x     , target.x      , MAX_MOVE_PER_TICK_MM);
  next.y      = smallStep(current.y     , target.y      , MAX_MOVE_PER_TICK_MM);
  next.z      = smallStep(current.z     , target.z      , MAX_MOVE_PER_TICK_MM);
  next.roll   = smallStep(current.roll  , target.roll   , MAX_TURN_PER_TICK_DEG);
  next.pitch  = smallStep(current.pitch , target.pitch  , MAX_TURN_PER_TICK_DEG);
  next.yaw    = smallStep(current.yaw   , target.yaw    , MAX_TURN_PER_TICK_DEG);
  return next;
}

bool samePose(const Pose& a, const Pose& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z &&
         a.roll == b.roll && a.pitch == b.pitch && a.yaw == b.yaw;
}

bool updatePose(Pose& current, const Pose& target){
  if (samePose(current, target)) return true;

  Pose next = smoothStep(current, target);
  if(!applyPose(next)) return false;
  current = next;

  return true;
}