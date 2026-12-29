#pragma once
#include "types.h"

// Locks both hips where they are. Returns false if a motor does not answer or refuses to start.
// Can be called again after a problem.
bool hip_motor_init();

// Call it every 10 ms
void hip_motor_move();

// False if a motor is not holding its position
bool hip_motor_holding();

// Fills the hip measurements and the cause of the last problem
void hip_motor_status(RobotStatus &status);
