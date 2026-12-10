#pragma once
#include "config.h"
#include "kinematics.h"
#include "Leg.h"
#include "Body.h"

// Call once every TICK_MS. False means no new servo commands were written.
bool updateGait();
bool gaitAtRest();
// Request body-relative travel and turning. Both share one stride limit.
void setWalkMotion(float forward, float left, float turn);

// Body axes: forward (+X), left (+Y). Pass a unit vector or (0, 0) to stop.
void setWalkDirection(float forward, float left);

// Turn in place: +1 left, -1 right, 0 stop.
void setTurnDirection(float turn);
