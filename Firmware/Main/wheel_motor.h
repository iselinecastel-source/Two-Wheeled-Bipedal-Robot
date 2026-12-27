#pragma once
#include "types.h"

void wheel_motor_init();

// Runs the FOC and velocity loops: call it as often as possible
void wheel_motor_move();

// Turns the power of both motors on or off
void wheel_motor_enable(bool on);

// Speed targets [rad/s]
void wheel_motor_setSpeed(float leftSpeed, float rightSpeed);

// Average speed of the two wheels [rad/s]
float wheel_speed();
