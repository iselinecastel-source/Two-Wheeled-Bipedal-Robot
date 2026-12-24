#pragma once
#include "types.h"

void wheel_motor_init();
void wheel_motor_move();
void wheel_motor_setSpeed(float leftSpeed, float rightSpeed);
float wheel_speed();