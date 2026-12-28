#pragma once

struct BalanceGains {
  double Kp_angle, Ki_angle, Kd_angle;
  double Kp_velocity, Ki_velocity, Kd_velocity;
  bool running;   // false: motors off
};

void balance_init();

// Applies one command. Returns false if it is not valid.
//   AP8     sets a gain (AP, AI, AD, VP, VI, VD)
//   AP+0.5  changes it by this amount
//   START, STOP
bool balance_command(String command);

BalanceGains balance_gains();

// Reads a command from the serial port. Returns true if one was applied.
bool balance_serial();

// False after STOP, or while all the angle gains are 0
bool balance_active();

// robot_pitch in degrees, robot_pitch_rate in deg/s, velocities in rad/s. Returns the wheel speed target [rad/s].
float balance_update(
    float robot_pitch,
    float robot_pitch_rate,
    float wheel_velocity,
    float joystick_velocity
);
