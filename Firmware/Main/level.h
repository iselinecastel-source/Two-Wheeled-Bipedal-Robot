#pragma once

// Keeps the body level from side to side: one leg gets longer and the other shorter.
//
// Only an I and a D term. The legs are position motors, so a P term would leave a part of the tilt, and in
// simulation it makes the robot sway. The I term removes the whole tilt, the D term slows the sway down.

void level_load();       // at startup
void level_save();       // if something changed. Only with the wheel motors off: writing stops both cores
bool level_unsaved();
bool level_calibrated();

// Call it every 10 ms. Returns the length to add to leg 1 and remove from leg 2 [motor turns].
//   roll, roll_rate   side tilt [deg], [deg/s], positive when leg 1 is too long
//   on                false: both legs go back to the same length
//   zero_progress     balance_zero_progress(). The roll is averaged at the same time, with equal legs, and
//                     becomes the one that the robot keeps. Without this calibration, the legs stay equal.
float level_update(float roll, float roll_rate, float RI, float RD, bool on, int zero_progress);
