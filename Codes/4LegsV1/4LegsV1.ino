#include <math.h>
#include "config.h"
#include "kinematics.h"
#include "Leg.h"
#include "Body.h"

uint32_t lastTick = 0;

void setup() {
  // legs initialization
  initLegs();
  delay(2000);

}

void loop() {
  // put your main code here, to run repeatedly:
  
  Pose target_Pose;

  uint32_t now = millis();
  if (now - lastTick >= TICK_MS) {
    lastTick = now;

    target_Pose = {0,0,0,
                  0,0,0};
    applyPose(target_Pose);
    delay(2000);
  
    target_Pose = {0,0,0,
                  15,0,0};
    applyPose(target_Pose);
    delay(2000);

    target_Pose = {0,0,0,
                  0,15,0};
    applyPose(target_Pose);
    delay(2000);

    target_Pose = {0,0,0,
                  0,0,15};
    applyPose(target_Pose);
    delay(2000);

    target_Pose = {50,0,0,
                  0,0,0};
    applyPose(target_Pose);
    delay(2000);

    target_Pose = {0,50,0,
                  0,0,0};
    applyPose(target_Pose);
    delay(2000);

    target_Pose = {0,0,30,
                  0,0,0};
    applyPose(target_Pose);
    delay(2000);
  }
  
}
