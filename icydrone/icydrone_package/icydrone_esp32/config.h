// config.h
#pragma once

// WiFi credentials - change to your network
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Networking
const uint16_t WIFI_PORT = 80;

// Motor pins (change to match your wiring)
#define M1_PIN 16
#define M2_PIN 17
#define M3_PIN 18
#define M4_PIN 19

// ESC pulse limits (microseconds)
const int ESC_MIN = 1000;
const int ESC_MAX = 2000;

// Safety limits
const int BASE_THROTTLE_MIN = ESC_MIN;
const int BASE_THROTTLE_MAX = 1800; // leave headroom

// IMU sample period (ms)
const unsigned long IMU_DT_MS = 10; // 100 Hz
