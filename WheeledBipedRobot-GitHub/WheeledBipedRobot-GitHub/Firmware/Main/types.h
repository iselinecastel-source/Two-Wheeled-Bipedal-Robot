#pragma once
#include <Arduino.h>

struct IMUData {
    float ax, ay, az;
    float gx, gy, gz;
    float temp;
    float pitch;
};

struct ControllerState {
  float lx = 0, ly = 0;        // stick gauche (L3), -1.0 a 1.0
  float rx = 0, ry = 0;        // stick droit (R3), -1.0 a 1.0
  uint8_t l2 = 0, r2 = 0;      // gachettes analogiques, 0-255 (spec reelle DS4)
  bool l1 = false, r1 = false;
  bool triangleBtn = false, circleBtn = false, crossBtn = false, squareBtn = false;
  bool dpadUp = false, dpadDown = false, dpadLeft = false, dpadRight = false;
  unsigned long lastUpdate = 0;
};