#include "Gait.h"

// FR, FL, BR, BL
// swing order is FR -> FL -> BL -> BR
static const uint8_t SWING_SLOT[NUM_LEGS] = {0, 1, 3, 2};

// Gait timing
static const uint16_t CYCLE_TICKS = 200;
static const float    PHASE_OFFSET = 0.25f;
// Pause at each quarter-cycle boundary BEFORE lifting the next foot.
static const uint16_t SHIFT_TICKS = 50; // 0.75 seconds at TICK_MS = 15
static const uint16_t QUARTER_TICKS = CYCLE_TICKS / 4;
// Move partway toward the support centroid. Full centroid needs a large shift.
static const float SHIFT_FRACTION = 0.3f;
static_assert(CYCLE_TICKS % 4 == 0, "Cycle must contain four equal slots");

// walkTick alone defines the leg phase. shiftTick counts grounded ticks.
static uint16_t walkTick = 0;
static uint16_t shiftTick = 0;
// requested comes from the joystick; stride is the direction applied this tick.
struct Stride {
  float forward;
  float left;
  float turn; // +1 turns left, -1 turns right
};
static Stride requested = {};
static Stride stride = {};
static Pose balancePose = {};

// Fixed endpoints for one grounded weight shift.
static Stride startStride = {};
static Stride endStride = {};
static Pose shiftStart = {};
static Pose shiftTarget = {};

void setWalkMotion(float forward, float left, float turn) {
  // Share available foot travel between translation and turning.
  const float demand = hypotf(forward, left) + fabsf(turn);
  const float scale = demand > 1 ? 1 / demand : 1;
  requested = {forward * scale, left * scale, turn * scale};
}

bool gaitAtRest() {
  return shiftTick == 0 && walkTick % QUARTER_TICKS == 0 &&
         stride.forward == 0 && stride.left == 0 && stride.turn == 0;
}

void setWalkDirection(float forward, float left) {
  setWalkMotion(forward, left, 0);
}

void setTurnDirection(float turn) {
  setWalkMotion(0, 0, turn);
}

// Foot path during swing: 5-point Bezier (lift, curve, mid, curve, touch down)
static Vec3 swingPoint(float t, float len, float height) {
  const Vec3 P[5] = {
    { -len / 2.0f, 0, 0      },   // lift off
    { -len / 8.0f, 0, height },   // lift curve
    {  0.0f,       0, height },   // mid point
    {  len / 8.0f, 0, height },   // down curve
    {  len / 2.0f, 0, 0      }    // touch down
  };
  const float W[5] = { 1, 4, 6, 4, 1 };   // Bezier weights

  float u = 1.0f - t;
  float b[5] = { u*u*u*u, u*u*u*t, u*u*t*t, u*t*t*t, t*t*t*t };

  Vec3 out = { 0, 0, 0 };
  for (uint8_t k = 0; k < 5; k++) {
    float w = W[k] * b[k];
    out.x += w * P[k].x;
    out.z += w * P[k].z;
  }
  return out;
}

// Foot offset of one leg at the current phase
static Vec3 footOffset(uint8_t leg, float cyclePhase) {

  float legPhase = cyclePhase - PHASE_OFFSET * SWING_SLOT[leg];
  if (legPhase < 0) legPhase += 1.0f;

  // Each leg swings for one quarter of the cycle.
  if (legPhase < PHASE_OFFSET) {
    const float swingProgress = legPhase / PHASE_OFFSET;
    return swingPoint(swingProgress, STEP_LENGTH, STEP_HEIGHT);
  }

  // For the other three quarters, the planted foot travels back in body axes.
  const float stanceProgress = (legPhase - PHASE_OFFSET) / (1.0f - PHASE_OFFSET);
  return {STEP_LENGTH * (0.5f - stanceProgress), 0, 0};
}

// Full foot position in the nominal body frame, BEFORE balance correction.
// Apply the stride vector to horizontal displacement and keep swing height.
static Vec3 gaitFoot(uint8_t leg, float cyclePhase, Stride direction) {
  Vec3 p = legToBody({STAND_X, STAND_Y, STAND_Z}, legs[leg]);
  Vec3 offset = footOffset(leg, cyclePhase);
  // Positive turn: swing around the body center to the left, push back in stance.
  if (direction.turn != 0) {
    const float footAngle = direction.turn * TURN_STRIDE_DEG * (offset.x / STEP_LENGTH);
    p = rotateZ(p, footAngle);
  }
  p.x += direction.forward * offset.x;
  p.y += direction.left * offset.x;
  p.z += offset.z;
  return p;
}

// Use the support triangle halfway through the upcoming swing.
// The other three feet move backward during stance, so this avoids aiming
// only at their positions at lift-off.
static Pose supportTarget(float cyclePhase, Stride direction) {
  uint8_t slot = walkTick / QUARTER_TICKS;
  Vec3 center = {0,0,0};
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    if (SWING_SLOT[i] == slot) continue; // exclude the upcoming swing leg
    Vec3 p = gaitFoot(i, cyclePhase + PHASE_OFFSET / 2.0f, direction);
    center.x += p.x / 3.0f;
    center.y += p.y / 3.0f;
  }
  return {SHIFT_FRACTION * center.x, SHIFT_FRACTION * center.y,
          0, 0, 0, 0};
}

// Keep gait generation separate from body correction and servo output.
static bool applyGait(float cyclePhase, const Pose& correction) {
  JointAngles angles[NUM_LEGS];
  for (uint8_t i = 0; i < NUM_LEGS; ++i) {
    Vec3 p = gaitFoot(i, cyclePhase, stride);
    p = bodyOrientation(p, correction);
    p = bodyToLeg(p, legs[i]);
    if (!solveIK(p, angles[i])) return false;
  }
  for (uint8_t i = 0; i < NUM_LEGS; ++i) writeLeg(legs[i], angles[i]);
  return true;
}

static bool isStopped(Stride direction) {
  return direction.forward == 0 && direction.left == 0 && direction.turn == 0;
}

static float interpolate(float from, float to, float progress) {
  return from + progress * (to - from);
}

// All four feet are down. Hold cyclePhase while shifting toward the next support triangle.
static bool updateWeightShift(float cyclePhase) {
  if (shiftTick == 0) {
    if (isStopped(stride) && isStopped(requested)) return true;

    // Sample the command once so the endpoints stay fixed throughout this shift.
    startStride = stride;
    endStride = requested;
    shiftStart = balancePose;
    shiftTarget = isStopped(endStride) ? Pose{} : supportTarget(cyclePhase, endStride);
  }

  const float progress = float(shiftTick + 1) / SHIFT_TICKS;
  const float blend = progress * progress * (3.0f - 2.0f * progress); // smoothstep
  stride.forward = interpolate(startStride.forward, endStride.forward, blend);
  stride.left = interpolate(startStride.left, endStride.left, blend);
  stride.turn = interpolate(startStride.turn, endStride.turn, blend);

  Pose nextPose = balancePose;
  nextPose.x = interpolate(shiftStart.x, shiftTarget.x, blend);
  nextPose.y = interpolate(shiftStart.y, shiftTarget.y, blend);
  if (!applyGait(cyclePhase, nextPose)) return false;
  balancePose = nextPose;

  ++shiftTick;
  if (shiftTick == SHIFT_TICKS) {
    stride = endStride;
    if (isStopped(stride)) shiftTick = 0; // Stay at this landing until the next command.
  }
  return true;
}

// Advance one walking tick with the current balance correction.
static bool advanceSwing() {
  const uint16_t nextTick = (walkTick + 1) % CYCLE_TICKS;
  const float nextPhase = float(nextTick) / CYCLE_TICKS;
  if (!applyGait(nextPhase, balancePose)) return false;
  walkTick = nextTick;
  shiftTick = 0;
  return true;
}

bool updateGait() {
  const bool atLanding = walkTick % QUARTER_TICKS == 0;
  if (atLanding) {
    // A release just before lift-off starts a stop transition with all feet down.
    if (shiftTick == SHIFT_TICKS && isStopped(requested)) shiftTick = 0;
    if (shiftTick < SHIFT_TICKS) {
      return updateWeightShift(float(walkTick) / CYCLE_TICKS);
    }
  }
  return advanceSwing();
}
