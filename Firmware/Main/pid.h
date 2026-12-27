#pragma once

void balance_init();

// Reads PID tuning commands from the serial port
void balance_serial();

// False while all the angle gains are 0
bool balance_active();

// robot_pitch in degrees, velocities in rad/s. Returns the wheel speed target [rad/s].
float balance_update(
    float robot_pitch,
    float wheel_velocity,
    float joystick_velocity
);
