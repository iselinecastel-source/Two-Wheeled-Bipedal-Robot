#pragma once
#include <math.h>

// Columns of the log files. To add one: add a line here, then fill it where the value is known.
// The names are sent to the computer, so Tools/record.py does not need to change.
//
// Signs are the ones used by the balance loops: a negative wheel speed drives forward.
// Hip positions and speeds are the ones of the motor, before the gearbox.

// 100 times per second
#define FAST_FIELDS(X) \
  X(accel_x_mps2) X(accel_y_mps2) X(accel_z_mps2) \
  X(gyro_x_rads) X(gyro_y_rads) X(gyro_z_rads) \
  X(pitch_deg) X(pitch_from_accel_deg) X(pitch_rate_degs) \
  X(roll_deg) X(roll_rate_degs) X(level_turns) \
  X(wheel1_pos_rad) X(wheel1_speed_rads) X(wheel1_target_rads) X(wheel1_voltage_v) \
  X(wheel2_pos_rad) X(wheel2_speed_rads) X(wheel2_target_rads) X(wheel2_voltage_v) \
  X(wheels_speed_rads) \
  X(hip1_pos_turns) X(hip1_target_turns) X(hip1_speed_turns_s) X(hip1_current_a) X(hip1_current_target_a) \
  X(hip2_pos_turns) X(hip2_target_turns) X(hip2_speed_turns_s) X(hip2_current_a) X(hip2_current_target_a) \
  X(height_pct) X(hip_stiffness) X(hip1_supply_v) X(hip1_supply_a) X(hip2_supply_v) X(hip2_supply_a) \
  X(speed_p_deg) X(speed_i_deg) X(speed_d_deg) X(balance_angle_deg) X(lean_target_deg) \
  X(angle_p_rads) X(angle_i_rads) X(angle_d_rads) X(command_rads) \
  X(joystick_forward) X(joystick_turn) X(speed_target_rads) X(turn_rads) \
  X(gain_ap) X(gain_ai) X(gain_ad) X(gain_vp) X(gain_vi) X(gain_vd) \
  X(running) X(lifted) X(hip_load_a) X(ready) X(control_late_us)

// Once per second. The encoder magnets are only measured while the wheels are off.
#define SLOW_FIELDS(X) \
  X(hip1_driver_temp_c) X(hip1_motor_temp_c) X(hip2_driver_temp_c) X(hip2_motor_temp_c) \
  X(hip1_torque_nm) X(hip1_torque_target_nm) X(hip1_nm_per_a) X(hip2_torque_nm) X(hip2_torque_target_nm) X(hip2_nm_per_a) \
  X(imu_temp_c) X(esp32_temp_c) \
  X(encoder1_gain) X(encoder1_magnitude) X(encoder2_gain) X(encoder2_magnitude) \
  X(encoder1_errors) X(encoder2_errors) \
  X(hip1_state) X(hip1_error) X(hip2_state) X(hip2_error) \
  X(wheel_loop_hz) X(wheel_loop_slowest_us) \
  X(can_missed) X(can_errors) X(log_lines_lost) X(free_memory_bytes)

// 1000 times per second, only with --wheels. Signs of the motors, not of the balance loops.
#define WHEELS_FIELDS(X) \
  X(wheel1_angle_rad) X(wheel1_speed_rads) X(wheel1_target_rads) X(wheel1_voltage_v) \
  X(wheel2_angle_rad) X(wheel2_speed_rads) X(wheel2_target_rads) X(wheel2_voltage_v)

#define LOG_FIELD(name) float name = NAN;
struct LogFast { FAST_FIELDS(LOG_FIELD) };
struct LogSlow { SLOW_FIELDS(LOG_FIELD) };
struct LogWheels { WHEELS_FIELDS(LOG_FIELD) };
#undef LOG_FIELD
