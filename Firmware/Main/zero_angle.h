#pragma once

// Pitch at which the robot balances, measured on the robot at a few heights of the legs.
// Between two of them, the angle is interpolated.

const int ZERO_COUNT = 5;                 // 0, 25, 50, 75 and 100 % of the height
const float ZERO_STEP = 100.0f / (ZERO_COUNT - 1);

void zero_angle_load();                   // from the flash memory, at startup
void zero_angle_save();                   // if something changed. Only with the motors off: writing stops both cores
bool zero_angle_unsaved();

int zero_angle_index(float height);       // calibration point at this height, -1 if none is close enough
void zero_angle_set(int index, float angle);
void zero_angle_clear();                  // forgets every point
float zero_angle_get(int index);          // [deg], NAN if not calibrated
bool zero_angle_calibrated();             // at least one point
bool zero_angle_known(float height);      // calibrated just below and just above this height
float zero_angle_at(float height);        // [deg], from the calibrated points around this height
