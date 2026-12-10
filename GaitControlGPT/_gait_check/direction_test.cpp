// Host test uses production sources, with only Arduino/servo output mocked.
#include "../Gait.cpp"
#include <cassert>
#include <iostream>
#include <limits>
SerialMock Serial;
Leg legs[4] = {
  {nullptr,0,0,0,-45,HIP_OFFSET,-HIP_OFFSET},
  {nullptr,0,0,0,45,HIP_OFFSET,HIP_OFFSET},
  {nullptr,0,0,0,-135,-HIP_OFFSET,-HIP_OFFSET},
  {nullptr,0,0,0,135,-HIP_OFFSET,HIP_OFFSET}
};
unsigned writes = 0;
void writeLeg(const Leg&, const JointAngles& a) {
  assert(std::isfinite(a.coxa) && std::isfinite(a.femur) && std::isfinite(a.tibia));
  ++writes;
}
Vec3 previous[4];
float maxJump = 0;
void tick() {
  assert(updateGait());
  int air = 0;
  for (int i=0; i<4; ++i) {
    Vec3 p = gaitFoot(i, float(walkTick)/CYCLE_TICKS, stride);
    if (p.z > STAND_Z + .001f) ++air;
    p = bodyOrientation(p, balancePose);
    float dx=p.x-previous[i].x, dy=p.y-previous[i].y, dz=p.z-previous[i].z;
    maxJump = std::max(maxJump, sqrtf(dx*dx+dy*dy+dz*dz));
    previous[i] = p;
  }
  assert(air <= 1 && maxJump < 5);
}
void ticks(int count) { while(count--) tick(); }
int main() {
  for(int i=0;i<4;++i) previous[i]=gaitFoot(i,0,stride);
  ticks(100); assert(writes == 0);
  // The convenience commands must honor the same stride limit as the joystick.
  setWalkDirection(3, 4);
  assert(fabsf(requested.forward - 0.6f) < 0.0001f);
  assert(fabsf(requested.left - 0.8f) < 0.0001f && requested.turn == 0);
  setTurnDirection(-2);
  assert(requested.forward == 0 && requested.left == 0 && requested.turn == -1);
  setWalkDirection(1,0);
  ticks(SHIFT_TICKS + QUARTER_TICKS/2);
  for(int angle=45;angle<=360;angle+=45) {
    uint16_t landing = ((walkTick / QUARTER_TICKS + 1)*QUARTER_TICKS)%CYCLE_TICKS;
    setWalkDirection(cosf(angle*DEG_TO_RAD),sinf(angle*DEG_TO_RAD));
    while(walkTick != landing) tick();
    ticks(SHIFT_TICKS);
    assert(walkTick == landing && stride.forward == requested.forward && stride.left == requested.left);
    tick(); assert(walkTick == (landing+1)%CYCLE_TICKS);
  }
  setWalkDirection(0,0);
  ticks(200);
  uint16_t heldPhase = walkTick;
  unsigned heldWrites = writes;
  ticks(100); assert(writes == heldWrites && heldPhase != 0);
  for(int i=0;i<4;++i) {
    Vec3 neutral = legToBody({STAND_X,STAND_Y,STAND_Z}, legs[i]);
    assert(fabsf(previous[i].x-neutral.x)<.001f && fabsf(previous[i].y-neutral.y)<.001f);
  }
  setWalkDirection(-1,0); ticks(SHIFT_TICKS);
  assert(walkTick == heldPhase);
  tick(); assert(walkTick == heldPhase+1);
  for (int sign : {1, -1}) {
    setTurnDirection(sign);
    ticks(210); // land, blend and begin turning from the preceding motion
    assert(stride.turn == sign && stride.forward == 0 && stride.left == 0);
    for (int k=0; k<400; ++k) {
      tick();
      for (int i=0;i<4;++i) {
        Vec3 neutral = legToBody({STAND_X,STAND_Y,STAND_Z},legs[i]);
        float phase = float(walkTick)/CYCLE_TICKS;
        Vec3 foot = gaitFoot(i,phase,stride);
        assert(fabsf(hypotf(foot.x,foot.y)-hypotf(neutral.x,neutral.y)) < .001f);
        float cross = neutral.x*foot.y-neutral.y*foot.x;
        assert(cross * sign * footOffset(i,phase).x >= -.001f);
      }
    }
  }
  setWalkDirection(0,0); ticks(210); assert(isStopped(stride));
  setWalkDirection(0,1); ticks(210); assert(stride.left == 1 && stride.turn == 0);
  std::cout << "PASS: phase continuity, grounded steering, neutral stop, restart, IK; max target change " << maxJump << " mm\n";
}
