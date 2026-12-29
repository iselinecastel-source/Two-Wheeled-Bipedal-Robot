#pragma once
#include "types.h"
#include "log_fields.h"

// Locks both hips where they are. Returns false if a motor does not answer or refuses to start.
// Can be called again after a problem.
bool hip_motor_init();

// Turns both hips off, so that the legs can be moved by hand. The robot must be held!
void hip_motor_release();

// Moves both legs slowly while it is called with 1 (up) or -1 (down). 0 stops them.
// The height at which the legs were locked is the lowest one.
void hip_motor_change_height(int direction);

// Call it every 10 ms
void hip_motor_move();

// False if a motor is not holding its position
bool hip_motor_holding();

// Fills the hip measurements and the cause of the last problem
void hip_motor_status(RobotStatus &status);

void hip_motor_log(LogFast &log);
void hip_motor_log(LogSlow &log);
