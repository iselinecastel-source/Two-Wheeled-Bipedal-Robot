#pragma once

// Keeps the body level from side to side: one leg gets longer and the other shorter.
//
// The I term removes the whole tilt, and the D term slows the sway down. The P term is 0 by default: the legs are
// position motors, so alone it would leave a part of the tilt, and in simulation it makes the robot sway.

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
