// globals.h
#pragma once

// Globals used by multiple modules

// throttle & arming
extern int baseThrottle;
extern bool isArmed;

// PID outputs (signed adj to add to baseThrottle)
extern int m1_adj;
extern int m2_adj;
extern int m3_adj;
extern int m4_adj;

// IMU angles (degrees)
extern float imuRollDeg;
extern float imuPitchDeg;
extern float imuYawDeg;
