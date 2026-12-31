#pragma once
#include "zero_angle.h"

// Gains chosen from the phone or the serial port, kept in the flash memory when the robot is off.
//
// Gain scheduling: the base gains are used at every height, except at the calibration heights that have
// their own. Between two heights, the gains change progressively.

struct Gains {
  float AP, AI, AD;    // angle loop
  float VP, VI;        // velocity loop
  float HS;            // stiffness of the hips
  float VD;            // velocity loop
  float RI, RD, RP;    // side level (level.h). New gains go last, to read the settings saved before they existed
};
const int GAIN_COUNT = sizeof(Gains) / sizeof(float);

void settings_load();          // at startup
void settings_save();          // if something changed. Only with the wheel motors off: writing stops both cores
bool settings_unsaved();

// Applies one command. Returns false if it is not valid.
//   AP8        sets a base gain (AP, AI, AD, VP, VI, VD, HS, RP, RI, RD), KM, the speed at full stick [km/h],
//              or LS, the speed of the legs [%/s]
//   AP+0.5     changes it by this amount
//   G2:AP+0.5  same for the third height (0 to 4), which gets its own gains if it had none
//   G2:BASE    this height uses the base gains again
bool settings_command(const char *command);

Gains settings_gains(float height);   // to use at this height [%]
const Gains &settings_base();
const Gains *settings_custom(int index);   // nullptr if this height uses the base gains
float settings_max_speed();
float settings_leg_speed();   // [% of the height per second]
