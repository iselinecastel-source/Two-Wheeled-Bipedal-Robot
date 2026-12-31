#include <Arduino.h>
#include <Preferences.h>
#include "level.h"
#include "hip_motor.h"
#include "logger.h"

const float ROLL_PER_TURN = 72;       // measured: side tilt when leg 1 is longer than leg 2 by one motor turn [deg]
const float MAX_SPEED = 1;            // [motor turns/s], about 72 deg/s
const float SLOPE_FILTER = 0.2f;      // [s] Faster, it could shake in simulation if the body swayed slowly
const float LEAN_SPEED = 15;          // how fast the lean of the sliders comes [deg/s]
const float MAX_ROLL = 60;            // more than this is a fall [deg]

static float level_roll = NAN;        // roll of the body on a flat floor, with equal legs [deg]
static bool unsaved = false;

void level_load() {
  Preferences memory;
  memory.begin("robot", true);
  level_roll = memory.getFloat("level_roll", NAN);
  memory.end();
}

void level_save() {
  if (!unsaved)
    return;
  unsaved = false;
  Preferences memory;
  memory.begin("robot", false);
  memory.putFloat("level_roll", level_roll);
  memory.end();
}

bool level_unsaved() {
  return unsaved;
}

bool level_calibrated() {
  return !isnan(level_roll);
}

static void update_calibration(float roll, int zero_progress) {
  static float sum = 0;
  static int count = 0;
  static int last_progress = -1;

  if (last_progress >= 99 && zero_progress < 0) {
    level_roll = sum / count;
    unsaved = true;
    log_event("Side level calibrated");
  }
  if (zero_progress <= 0)   // not running, or it started again because the robot moved
    sum = count = 0;
  if (zero_progress >= 0) {
    sum += roll;
    count++;
  }
  last_progress = zero_progress;
}

float level_update(float roll, float roll_rate, float lean_wanted, float RP, float RI, float RD, bool on, bool wait, int zero_progress) {
  static float integral = 0;          // [deg]
  static float difference = 0;        // [motor turns]
  static float lean = 0;              // [deg]
  static float slope = 0;             // of the ground [deg]
  const float LIMIT = hip_motor_max_difference() * ROLL_PER_TURN;   // one leg at the top, the other at the bottom

  update_calibration(roll, zero_progress);

  if (on && wait)
    return difference;

  const float LEAN_STEP = LEAN_SPEED * 0.01f;
  if (!on || zero_progress >= 0)
    lean_wanted = 0;
  lean += constrain(lean_wanted - lean, -LEAN_STEP, LEAN_STEP);

  // The tilt of the body is the slope of the ground plus the tilt made by the legs, which the hip motors measure.
  // So the slope is known at once, even while the legs are still moving or stuck.
  float measured_slope = roll - level_roll - ROLL_PER_TURN * hip_motor_difference();
  if (on && zero_progress < 0 && !isnan(measured_slope))
    slope += (measured_slope - slope) * 0.01f / SLOPE_FILTER;
  else
    slope = 0;

  float correction = 0;               // [deg]
  float error = roll - level_roll - lean;   // NAN if not calibrated
  if (on && zero_progress < 0 && fabsf(error) < MAX_ROLL && (RP > 0 || RI > 0 || RD > 0)) {
    integral = constrain(integral + RI * error * 0.01f, -LIMIT, LIMIT);
    correction = constrain(RP * slope + integral + RD * roll_rate, -LIMIT, LIMIT);
  } else {
    integral = 0;
  }

  const float STEP = MAX_SPEED * 0.01f;
  float wanted = constrain(lean - correction, -LIMIT, LIMIT) / ROLL_PER_TURN;
  difference += constrain(wanted - difference, -STEP, STEP);
  return difference;
}
