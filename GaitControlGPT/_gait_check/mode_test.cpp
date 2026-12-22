#include "../Gait.cpp"
#include "../GaitControlGPT.ino"
#include <cassert>
SerialMock Serial;
Leg legs[4]={{nullptr,0,0,0,-45,HIP_OFFSET,-HIP_OFFSET},{nullptr,0,0,0,45,HIP_OFFSET,HIP_OFFSET},{nullptr,0,0,0,-135,-HIP_OFFSET,-HIP_OFFSET},{nullptr,0,0,0,135,-HIP_OFFSET,HIP_OFFSET}};
void writeLeg(const Leg&,const JointAngles&){}
void initLegs(){}
void initBattery(){}
void getBatteryLevel(){}
bool sampleAttitude(){return true;}
float KalmanAngleX=0, KalmanAngleY=0;
void recordAttitude(const AttitudeSample&){}
bool initMPU(){return true;}
bool beginWebControl(const char*,const char*){return true;}
ControlInput updateWebControl(bool,bool){return {};}
int feedbackTicks=0;
void bodyBalance(Pose&,Pose& target){++feedbackTicks;target.roll=4;}
void run(ControlInput input,int count){while(count--)assert(updateRobot(input));}
int main(){
  currentPose=NEUTRAL;
  ControlInput input;
  input.forward=1;input.yaw=-1;run(input,73);
  assert(stride.forward>0 && stride.turn<0 && walkTick==23);
  input.mode=ControlMode::Body;input.roll=1;
  run(input,1);assert(activeMode==ControlMode::Walk);
  run(input,150);assert(gaitAtRest() && activeMode==ControlMode::Body);
  assert(currentPose.x==15 && currentPose.roll==8 && currentPose.yaw==-8);
  input.mode=ControlMode::Balance;run(input,1);assert(feedbackTicks==0);
  run(input,80);assert(currentPose.roll==4 && currentPose.x==0 && feedbackTicks>0);
  run(ControlInput{},80);assert(activeMode==ControlMode::Walk && gaitAtRest() && samePose(currentPose,NEUTRAL));
  std::cout<<"PASS: combined stride, grounded handoff, body pose, balance dispatch, neutral return\n";
}
