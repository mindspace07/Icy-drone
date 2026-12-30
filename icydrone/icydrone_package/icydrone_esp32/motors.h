// motors.h
#pragma once
#ifndef MOTORS_H
#define MOTORS_H

#include <ESP32Servo.h>
#include "config.h"
#include "globals.h"

Servo motor1, motor2, motor3, motor4;

void initMotors() {
  motor1.attach(M1_PIN, ESC_MIN, ESC_MAX);
  motor2.attach(M2_PIN, ESC_MIN, ESC_MAX);
  motor3.attach(M3_PIN, ESC_MIN, ESC_MAX);
  motor4.attach(M4_PIN, ESC_MIN, ESC_MAX);

  // Ensure zero throttle on startup
  motor1.writeMicroseconds(ESC_MIN);
  motor2.writeMicroseconds(ESC_MIN);
  motor3.writeMicroseconds(ESC_MIN);
  motor4.writeMicroseconds(ESC_MIN);

  Serial.println("Motors initialized.");
}

// Apply computed motor outputs; check arming before sending throttle
void applyMotorOutputs() {
  int m1 = baseThrottle + m1_adj;
  int m2 = baseThrottle + m2_adj;
  int m3 = baseThrottle + m3_adj;
  int m4 = baseThrottle + m4_adj;

  m1 = constrain(m1, ESC_MIN, ESC_MAX);
  m2 = constrain(m2, ESC_MIN, ESC_MAX);
  m3 = constrain(m3, ESC_MIN, ESC_MAX);
  m4 = constrain(m4, ESC_MIN, ESC_MAX);

  if (isArmed) {
    motor1.writeMicroseconds(m1);
    motor2.writeMicroseconds(m2);
    motor3.writeMicroseconds(m3);
    motor4.writeMicroseconds(m4);
  } else {
    motor1.writeMicroseconds(ESC_MIN);
    motor2.writeMicroseconds(ESC_MIN);
    motor3.writeMicroseconds(ESC_MIN);
    motor4.writeMicroseconds(ESC_MIN);
  }

  // debug print (comment out if noisy)
  #ifdef SERIAL_DEBUG
  Serial.printf("BT:%d | adj:%d,%d,%d,%d -> out:%d,%d,%d,%d\n",
                baseThrottle, m1_adj, m2_adj, m3_adj, m4_adj, m1, m2, m3, m4);
  #endif
}

#endif
