#include <Arduino.h>
#include <Preferences.h>
#include "zero_angle.h"

const float DEFAULT_ANGLE = -1.5f;     // before any calibration [deg]
const float HEIGHT_TOLERANCE = 5;      // [%]

static float angles[ZERO_COUNT] = {NAN, NAN, NAN, NAN, NAN};
static bool unsaved = false;

void zero_angle_load() {
  Preferences memory;
  memory.begin("robot", true);
  if (memory.getBytesLength("zeros") == sizeof(angles))
    memory.getBytes("zeros", angles, sizeof(angles));
  memory.end();
}

void zero_angle_save() {
  if (!unsaved)
    return;
  Preferences memory;
  memory.begin("robot", false);
  if (memory.putBytes("zeros", angles, sizeof(angles)) == sizeof(angles))
    unsaved = false;
  memory.end();
}

bool zero_angle_unsaved() {
  return unsaved;
}

int zero_angle_index(float height) {
  int index = constrain((int)lroundf(height / ZERO_STEP), 0, ZERO_COUNT - 1);
  return fabsf(height - index * ZERO_STEP) <= HEIGHT_TOLERANCE ? index : -1;
}

void zero_angle_set(int index, float angle) {
  angles[index] = angle;
  unsaved = true;
}

void zero_angle_clear() {
  for (float &angle : angles)
    angle = NAN;
  unsaved = true;
}

float zero_angle_get(int index) {
  return angles[index];
}

bool zero_angle_calibrated() {
  for (float angle : angles)
    if (!isnan(angle))
      return true;
  return false;
}

bool zero_angle_known(float height) {
  float position = constrain(height / ZERO_STEP, 0.0f, (float)(ZERO_COUNT - 1));
  int near = lroundf(position);
  if (fabsf(position - near) * ZERO_STEP <= HEIGHT_TOLERANCE)
    return !isnan(angles[near]);
  return !isnan(angles[(int)position]) && !isnan(angles[(int)position + 1]);
}

float zero_angle_at(float height) {
  int below = -1, above = -1;   // closest calibrated points
  for (int i = 0; i < ZERO_COUNT; i++) {
    if (isnan(angles[i]))
      continue;
    if (i * ZERO_STEP <= height)
      below = i;
    else if (above < 0)
      above = i;
  }
  if (below < 0 && above < 0)
    return DEFAULT_ANGLE;
  if (below < 0)
    return angles[above];
  if (above < 0)
    return angles[below];
  float ratio = (height - below * ZERO_STEP) / ((above - below) * ZERO_STEP);
  return angles[below] + ratio * (angles[above] - angles[below]);
}
