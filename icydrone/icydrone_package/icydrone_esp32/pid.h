// pid.h
#pragma once
#ifndef PID_H
#define PID_H

#include "config.h"
#include "globals.h"
#include <math.h>

// PID params - Kp ~0.6
static float Kp_pitch = 0.60f;
static float Ki_pitch = 0.005f;
static float Kd_pitch = 0.02f;

static float Kp_roll  = 0.60f;
static float Ki_roll  = 0.005f;
static float Kd_roll  = 0.02f;

static float Kp_yaw   = 0.45f;
static float Ki_yaw   = 0.002f;
static float Kd_yaw   = 0.01f;

// setpoints
static float setPitch = 0.0f;
static float setRoll  = 0.0f;
static float setYaw   = 0.0f;

// integrators & previous errors
static float prevErrP = 0.0f, prevErrR = 0.0f, prevErrY = 0.0f;
static float intP = 0.0f, intR = 0.0f, intY = 0.0f;

void initPID() {
  baseThrottle = ESC_MIN;
  isArmed = false;
  prevErrP = prevErrR = prevErrY = 0.0f;
  intP = intR = intY = 0.0f;
}

// reset integrators
void resetPIDIntegrals() {
  intP = intR = intY = 0.0f;
  prevErrP = prevErrR = prevErrY = 0.0f;
}

void updatePID() {
  // errors (set - measured)
  float eP = setPitch - imuPitchDeg;
  float eR = setRoll  - imuRollDeg;
  float eY = setYaw   - imuYawDeg;

  float dt = IMU_DT_MS / 1000.0f;

  // integrator with simple anti-windup clamping
  intP += eP * dt;
  intR += eR * dt;
  intY += eY * dt;

  float intMax = 50.0f;
  intP = constrain(intP, -intMax, intMax);
  intR = constrain(intR, -intMax, intMax);
  intY = constrain(intY, -intMax, intMax);

  float dP = (eP - prevErrP) / dt;
  float dR = (eR - prevErrR) / dt;
  float dY = (eY - prevErrY) / dt;

  float outP = Kp_pitch * eP + Ki_pitch * intP + Kd_pitch * dP;
  float outR = Kp_roll  * eR + Ki_roll  * intR + Kd_roll  * dR;
  float outY = Kp_yaw   * eY + Ki_yaw   * intY + Kd_yaw   * dY;

  prevErrP = eP; prevErrR = eR; prevErrY = eY;

  // motor mixing (X configuration)
  // M1: front-left, M2: front-right, M3: rear-right, M4: rear-left
  m1_adj = (int) (  outP + outR - outY );
  m2_adj = (int) (  outP - outR + outY );
  m3_adj = (int) ( -outP - outR - outY );
  m4_adj = (int) ( -outP + outR + outY );

  // clip adjustments
  int maxAdj = 450;
  m1_adj = constrain(m1_adj, -maxAdj, maxAdj);
  m2_adj = constrain(m2_adj, -maxAdj, maxAdj);
  m3_adj = constrain(m3_adj, -maxAdj, maxAdj);
  m4_adj = constrain(m4_adj, -maxAdj, maxAdj);
}

#endif
