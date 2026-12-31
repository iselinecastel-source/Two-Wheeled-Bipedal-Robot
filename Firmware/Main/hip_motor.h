#pragma once
#include "types.h"
#include "log_fields.h"

// Locks both hips where they are. Returns false if a motor does not answer or refuses to start.
// Can be called again after a problem.
bool hip_motor_init();

// Turns both hips off, so that the legs can be moved by hand. The robot must be held!
void hip_motor_release();

// The height at which the legs were locked is the lowest one, 0 %.
void hip_motor_set_speed(float percent_per_second);
void hip_motor_go_to(float percent);
void hip_motor_step(int percent);   // from the last height asked, rounded to 1 %
void hip_motor_stop();
int hip_motor_direction();          // 1 = going up, -1 = going down, 0 = arrived

// Moves both legs together. Call it every 10 ms. A leg that stays blocked for 2 s, or needs too much current,
// stops both.
//   direction    1 or -1 while an arrow is held, 0 = go to the last height asked
//   beyond_max   may go above 100 %, slowly, to choose a new maximum
void hip_motor_change_height(int direction, bool beyond_max);

// Makes leg 1 longer than leg 2 [motor turns], to keep the body level. The average height stays the same,
// except near the lowest and highest positions. Applied by hip_motor_change_height().
void hip_motor_set_difference(float turns);
float hip_motor_max_difference();   // when one leg is at 0 % and the other at 100 % [motor turns]
float hip_motor_difference();       // real length of leg 1 minus leg 2 [motor turns]

// The present height becomes 100 %. The legs can be locked, or free and moved by hand since
// they were locked at their lowest position.
bool hip_motor_set_max_height();
void hip_motor_load_settings();   // at startup
void hip_motor_save_settings();   // if something changed. Only with the wheel motors off: writing stops both cores

float hip_motor_height();          // measured, average of the two legs [%]
float hip_motor_target_height();   // [%]
float hip_motor_load();            // average current that carries the robot, filtered [A]. About 0 in the air
bool hip_motor_moving();           // the height changed less than 1 s ago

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
