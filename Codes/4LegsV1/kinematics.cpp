#include "config.h"
#include "kinematics.h"
#include <math.h>


//=====================================================
//  Rotations
//=====================================================
Vec3 rotateX(Vec3 v, float degrees) {
  float c = cos(degrees * DEG_TO_RAD);
  float s = sin(degrees * DEG_TO_RAD);
  return { v.x,
           v.y * c - v.z * s,
           v.y * s + v.z * c };
}

Vec3 rotateY(Vec3 v, float degrees) {
  float c = cos(degrees * DEG_TO_RAD);
  float s = sin(degrees * DEG_TO_RAD);
  return {  v.x * c + v.z * s,
            v.y,
           -v.x * s + v.z * c };
}

Vec3 rotateZ(Vec3 v, float degrees) {
  float c = cos(degrees * DEG_TO_RAD);
  float s = sin(degrees * DEG_TO_RAD);
  return { v.x * c - v.y * s,
           v.x * s + v.y * c,
           v.z };
}



static bool inRange(float value, float low, float high) {
  return value >= low && value <= high;
}

bool solveIK(const Vec3& foot, JointAngles& out) {
  // Looking from above: how far the foot is from the coxa axis, then
  // subtract the coxa link to get the distance from the femur joint.
  float horizontal = sqrt(foot.x * foot.x + foot.y * foot.y) - COXA_LEN;

  // Straight-line distance from the femur joint to the foot.
  float reach = sqrt(foot.z * foot.z + horizontal * horizontal);

  // reject too far to reach
  if (reach > FEMUR_LEN + TIBIA_LEN) return false;
  if (reach < abs(FEMUR_LEN - TIBIA_LEN)) return false;

  // Law of cosines for the triangle femur - tibia - reach.
  float cosFemur = (reach * reach + FEMUR_LEN * FEMUR_LEN - TIBIA_LEN * TIBIA_LEN)
                   / (2 * FEMUR_LEN * reach);
  float cosTibia = (FEMUR_LEN * FEMUR_LEN + TIBIA_LEN * TIBIA_LEN - reach * reach)
                   / (2 * FEMUR_LEN * TIBIA_LEN);
  cosFemur = constrain(cosFemur, -1.0f, 1.0f);   // guard against rounding error
  cosTibia = constrain(cosTibia, -1.0f, 1.0f);

  // +x is straight out, which is the coxa servo's 90 degree center position.
  // A foot toward +y (counter-clockwise) increases the angle.
  float coxa  = 90.0f + atan2(foot.y, foot.x) * RAD_TO_DEG;
  float femur = (acos(cosFemur) + atan2(horizontal, -foot.z)) * RAD_TO_DEG;
  float tibia = 180.0f - TIBIA_OFFSET - acos(cosTibia) * RAD_TO_DEG;

  // Reject angle limit
  if (!inRange(coxa,  COXA_MIN_DEG,  COXA_MAX_DEG))  return false;
  if (!inRange(femur, FEMUR_MIN_DEG, FEMUR_MAX_DEG)) return false;
  if (!inRange(tibia, TIBIA_MIN_DEG, TIBIA_MAX_DEG)) return false;

  out = { coxa, femur, tibia };
  return true;
}
