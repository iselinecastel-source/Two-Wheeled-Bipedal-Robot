#pragma once

// Keeps the body level from side to side: one leg gets longer and the other shorter.
//
// RP is the part of the slope of the ground that the legs correct directly (0 to 1), without waiting for the body to
// be level: fast. The I term removes the tilt that is left: slow, but exact. The D term slows the sway down.

void level_load();       // at startup
void level_save();       // if something changed. Only with the wheel motors off: writing stops both cores
bool level_unsaved();
bool level_calibrated();

// Call it every 10 ms. Returns the length to add to leg 1 and remove from leg 2 [motor turns].
//   roll, roll_rate   side tilt [deg], [deg/s], positive when leg 1 is too long
//   lean_wanted       side tilt to keep instead of 0 [deg]. It also works without the calibration and the gains
//   on                false: both legs go back to the same length
//   wait              true: the legs keep their present difference
//   zero_progress     balance_zero_progress(). The roll is averaged at the same time, with equal legs, and
//                     becomes the one that the robot keeps. Without this calibration, the legs stay equal.
float level_update(float roll, float roll_rate, float lean_wanted, float RP, float RI, float RD, bool on, bool wait, int zero_progress);
