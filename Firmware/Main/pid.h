#pragma once

struct BalanceGains {
  double Kp_angle, Ki_angle, Kd_angle;
  double Kp_velocity, Ki_velocity, Kd_velocity;
  double max_speed;   // at full stick [km/h]
  bool running;       // false: motors off
};

void balance_init();

// Applies one command. Returns false if it is not valid.
//   AP8     sets a gain (AP, AI, AD, VP, VI, VD)
//   KM1.2   sets the speed at full stick [km/h]
//   AP+0.5  changes it by this amount
//   START, STOP
bool balance_command(String command);

BalanceGains balance_gains();

// Applies a command from the serial port and prints the gains. Returns false if it is not valid.
bool balance_serial(const String &line);

// What each part of the two loops asks for, for the logs
struct BalanceTerms {
  float speed_p, speed_i;                // around the balance angle [deg]
  float balance_angle, lean_target;      // [deg]
  float angle_p, angle_i, angle_d;       // [rad/s]
};
BalanceTerms balance_terms();

// Forgets the correction learned so far. The calibrated angles are kept.
void balance_forget_angle();

// Progress of the balance angle calibration (command ZERO) [%], -1 = not running
int balance_zero_progress();

// False while the robot has not caught up with the last change of height, or when its balance angle
// is too far to go higher. The legs wait, so that the balance angle can follow them.
bool balance_height_allowed(int direction);

// True while the robot is held in the air: the wheels are off, and start again on the ground
bool balance_lifted();

// False after STOP, in the air, or while all the angle gains are 0
bool balance_active();

// robot_pitch in degrees, robot_pitch_rate in deg/s, velocities in rad/s. Returns the wheel speed target [rad/s].
float balance_update(
    float robot_pitch,
    float robot_pitch_rate,
    float wheel_velocity,
    float joystick_velocity,
    float height,
    float hip_load
);
