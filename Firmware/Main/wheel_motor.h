#pragma once
#include "types.h"
#include "log_fields.h"

// The wheels have a processor core of their own: loop() only calls wheel_motor_move().
// All the other functions are called from the control task, on the other core.

void wheel_motor_init();

// Aligns both encoders with their motor, about 5 s. The wheels move slightly and must be free to turn.
void wheel_motor_align();

// False if this wheel (1 or 2) failed its alignment
bool wheel_motor_ready(int wheel);

// Runs the FOC and velocity loops: call it as often as possible
void wheel_motor_move();

// Turns the power of both motors on or off
void wheel_motor_enable(bool on);

// Speed targets [rad/s]
void wheel_motor_setSpeed(float leftSpeed, float rightSpeed);

// Average speed of the two wheels [rad/s]
float wheel_speed();

// Number of wheel_motor_move() passes since startup
uint32_t wheel_motor_passes();

extern const float SUPPLY_VOLTAGE;   // [V]

void wheel_motor_log(LogFast &log);
void wheel_motor_log(LogSlow &log);
