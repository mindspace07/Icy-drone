// wifi_comm.h
#pragma once
#ifndef WIFI_COMM_H
#define WIFI_COMM_H

#include <WiFi.h>
#include "config.h"
#include "globals.h"
#include "safety.h"
#include "pid.h"
#include "motors.h"

WiFiServer server(WIFI_PORT);

void initWiFi() {
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nFailed to connect to WiFi. Check credentials or use AP mode.");
    // still start server for AP fallback (optional)
    server.begin();
  } else {
    Serial.println("\nWiFi connected. IP: ");
    Serial.println(WiFi.localIP());
    server.begin();
  }
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  Serial.println("CMD: " + cmd);

  if (cmd == "ARM") {
    bool ok = armMotors();
    if (ok) resetPIDIntegrals();
  } else if (cmd == "DISARM") {
    disarmMotors();
  } else if (cmd == "CAL") {
    calibrateESCs();
  } else if (cmd.startsWith("THROT_UP")) {
    baseThrottle = constrain(baseThrottle + 25, BASE_THROTTLE_MIN, BASE_THROTTLE_MAX);
  } else if (cmd.startsWith("THROT_DOWN")) {
    baseThrottle = constrain(baseThrottle - 25, BASE_THROTTLE_MIN, BASE_THROTTLE_MAX);
  } else if (cmd.startsWith("THROT ")) { // THROT <value>
    int t = cmd.substring(6).toInt();
    baseThrottle = constrain(t, BASE_THROTTLE_MIN, BASE_THROTTLE_MAX);
  } else if (cmd.startsWith("SETP ")) { // SETP <deg>
    float v = cmd.substring(5).toFloat();
    setPitch = v;
  } else if (cmd.startsWith("SETR ")) { // SETR <deg>
    float v = cmd.substring(5).toFloat();
    setRoll = v;
  } else if (cmd.startsWith("SETY ")) { // SETY <deg>
    float v = cmd.substring(5).toFloat();
    setYaw = v;
  } else if (cmd == "STOP") {
    baseThrottle = ESC_MIN;
  } else {
    Serial.println("Unknown command");
  }
}

// non-blocking check for clients; accepts multiple short commands during connection
void checkWiFiCommands() {
  WiFiClient client = server.available();
  if (!client) return;

  Serial.println("Client connected.");
  String buffer = "";
  unsigned long tstart = millis();
  while (client.connected() && millis() - tstart < 10000) {
    if (client.available()) {
      char ch = client.read();
      if (ch == '\n') {
        handleCommand(buffer);
        client.println("ACK: " + buffer);
        buffer = "";
      } else if (ch != '\r') {
        buffer += ch;
      }
      tstart = millis(); // reset timeout on incoming data
    } else {
      delay(1);
    }
  }
  client.stop();
  Serial.println("Client disconnected.");
}

#endif
