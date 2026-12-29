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
// Call it every 10 ms. A leg that stays blocked for 2 s, or needs too much current, stops both.
// beyond_max: may go above 100 %, to choose a new maximum.
void hip_motor_change_height(int direction, bool beyond_max = false);

// Makes leg 1 longer than leg 2 [motor turns], to keep the body level. The average height stays the same,
// except near the lowest and highest positions. Applied by hip_motor_change_height().
void hip_motor_set_difference(float turns);

// The present height becomes 100 %. The legs can be locked, or free and moved by hand since
// they were locked at their lowest position.
bool hip_motor_set_max_height();
void hip_motor_load_settings();   // at startup
void hip_motor_save_settings();   // if something changed. Only with the wheel motors off: writing stops both cores

float hip_motor_height();          // measured, average of the two legs [%]
float hip_motor_target_height();   // [%]
float hip_motor_load();            // average current that carries the robot, filtered [A]. About 0 in the air
bool hip_motor_moving();           // the height changed less than 1 s ago
bool hip_motor_blocked();          // true until the legs are asked to stop or to go the other way

// Stiffness of the hips, from 1: 1 = the original PID of the motors, 2 = twice stiffer.
// Call it every 10 ms. Too stiff, the motors vibrate, first when the legs carry no weight.
void hip_motor_set_stiffness(float wanted);

// Call it every 10 ms
void hip_motor_move();

// False if a motor is not holding its position
bool hip_motor_holding();

// Fills the hip measurements and the cause of the last problem
void hip_motor_status(RobotStatus &status);

void hip_motor_log(LogFast &log);
void hip_motor_log(LogSlow &log);
