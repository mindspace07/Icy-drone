// safety.h
#pragma once
#ifndef SAFETY_H
#define SAFETY_H

#include "config.h"
#include "globals.h"
#include <Arduino.h>

unsigned long armTime = 0;
const unsigned long ARMED_TIMEOUT_MS = 10UL * 60UL * 1000UL; // 10 minutes

void initSafety() {
  isArmed = false;
  baseThrottle = ESC_MIN;
}

void calibrateESCs() {
  Serial.println("Starting ESC calibration. Make sure props are OFF!");
  // send max then min pulses (common ESC calibration)
  motor1.writeMicroseconds(ESC_MAX);
  motor2.writeMicroseconds(ESC_MAX);
  motor3.writeMicroseconds(ESC_MAX);
  motor4.writeMicroseconds(ESC_MAX);
  delay(2000);
  motor1.writeMicroseconds(ESC_MIN);
  motor2.writeMicroseconds(ESC_MIN);
  motor3.writeMicroseconds(ESC_MIN);
  motor4.writeMicroseconds(ESC_MIN);
  delay(2000);
  Serial.println("ESC calibration done.");
}

bool armMotors() {
  if (isArmed) {
    Serial.println("Already armed.");
    return true;
  }
  // require throttle very low to arm
  if (baseThrottle <= ESC_MIN + 50) {
    isArmed = true;
    armTime = millis();
    Serial.println("Armed!");
    return true;
  } else {
    Serial.println("Throttle too high to arm. Lower throttle and try again.");
    return false;
  }
}

void disarmMotors() {
  isArmed = false;
  baseThrottle = ESC_MIN;
  Serial.println("Disarmed.");
}

void safetyCheckAndApplyMotors() {
  if (!isArmed) {
    // ensure motors at min
    motor1.writeMicroseconds(ESC_MIN);
    motor2.writeMicroseconds(ESC_MIN);
    motor3.writeMicroseconds(ESC_MIN);
    motor4.writeMicroseconds(ESC_MIN);
    return;
  }

  // auto-disarm if timeout
  if ((millis() - armTime) > ARMED_TIMEOUT_MS) {
    disarmMotors();
    return;
  }

  // apply motor outputs
  applyMotorOutputs();
}

#endif
