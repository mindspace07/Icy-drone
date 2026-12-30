// main.ino
#include "config.h"
#include "globals.h"

// define globals
int baseThrottle = ESC_MIN;
bool isArmed = false;

int m1_adj = 0, m2_adj = 0, m3_adj = 0, m4_adj = 0;
float imuRollDeg = 0.0f, imuPitchDeg = 0.0f, imuYawDeg = 0.0f;

#include "motors.h"
#include "imu.h"
#include "pid.h"
#include "wifi_comm.h"
#include "safety.h"

unsigned long lastIMU = 0;

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ICYDRONE ESP32 ===");

  initSafety();
  initMotors();
  initIMU();
  initPID();
  initWiFi();

  Serial.println("Setup complete. Use PC app to ARM and send gestures.");
}

void loop() {
  // handle incoming commands (non-blocking)
  checkWiFiCommands();

  // IMU + PID control loop at IMU_DT_MS
  unsigned long now = millis();
  if (now - lastIMU >= IMU_DT_MS) {
    lastIMU = now;

    readIMU();         // updates imuRollDeg, imuPitchDeg, imuYawDeg
    updatePID();       // computes m?_adj
    safetyCheckAndApplyMotors(); // apply motor outputs if armed and safe
  }

  // small yield
  delay(1);
}
