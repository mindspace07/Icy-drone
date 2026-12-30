// imu.h
#pragma once
#ifndef IMU_H
#define IMU_H

#include <Wire.h>
#include <MPU6050.h>
#include "config.h"
#include "globals.h"

MPU6050 mpu;
unsigned long lastIMUtime = 0;

void initIMU() {
  Wire.begin();
  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed!");
    while (1) { delay(1000); Serial.println("MPU fail"); }
  }
  Serial.println("MPU6050 OK");
  delay(100);
  lastIMUtime = millis();
}

void readIMU() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = millis();
  float dt = (now - lastIMUtime) / 1000.0f;
  if (dt <= 0) dt = IMU_DT_MS / 1000.0f;
  lastIMUtime = now;

  // convert gyro LSB to deg/s
  float gx_dps = gx / 131.0f;
  float gy_dps = gy / 131.0f;
  float gz_dps = gz / 131.0f;

  // accel to g
  float ax_f = ax / 16384.0f;
  float ay_f = ay / 16384.0f;
  float az_f = az / 16384.0f;

  float accRoll = atan2(ay_f, az_f) * 57.2958f;
  float accPitch = atan2(-ax_f, sqrt(ay_f*ay_f + az_f*az_f)) * 57.2958f;

  // complementary filter
  const float alpha = 0.96f;
  imuRollDeg  = alpha * (imuRollDeg + gx_dps * dt) + (1.0f - alpha) * accRoll;
  imuPitchDeg = alpha * (imuPitchDeg + gy_dps * dt) + (1.0f - alpha) * accPitch;
  imuYawDeg   = imuYawDeg + gz_dps * dt;

  // normalize yaw
  if (imuYawDeg > 360.0f || imuYawDeg < -360.0f) imuYawDeg = fmod(imuYawDeg, 360.0f);
}

#endif
