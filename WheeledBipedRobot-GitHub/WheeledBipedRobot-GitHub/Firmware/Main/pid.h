#pragma once

void balance_init();

void balance_serial();

float balance_update(
    float robot_pitch,
    float wheel_velocity,
    float joystick_velocity
);