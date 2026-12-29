#pragma once
#include <Arduino.h>

struct IMUData {
  float ax, ay, az;   // acceleration [m/s^2]
  float gx, gy, gz;   // angular rate [rad/s]
  float temp;         // [°C]
  float pitch;        // filtered pitch angle [deg]
  float accel_pitch;  // from the accelerometer only [deg]
  float pitch_rate;   // from the gyro, without its offset [deg/s]
  float roll;         // filtered side tilt, positive when leg 1 is too long [deg]
  float roll_rate;    // [deg/s]
};

// Shown on the phone
struct RobotStatus {
  bool initializing;
  bool wheel1_ok, wheel2_ok, imu_ok, hips_ok;
  bool hips_released;      // off on purpose, to move the legs by hand
  float height;            // of the legs, 0 = where they were locked, 100 = highest [%]
  bool legs_blocked;
  bool legs_waiting;       // asked to move, but the robot has to balance first
  float leg1_angle, leg2_angle;   // measured from the lowest position [deg]
  float max_leg_angle;     // rotation of the legs between 0 and 100 % [deg]
  float hip_stiffness;     // 1 = original PID of the motors, NAN until the torque of the motors is measured
  float pitch;             // [deg]
  float roll;              // side tilt [deg]
  float level_difference;  // leg 1 longer than leg 2, to keep the body level [motor turns]
  float wheel_speed;       // average of the two wheels [rad/s]
  float command;           // speed asked by the balance loops [rad/s]
  uint32_t foc_rate;       // passes of the wheel control loop per second
  float hip_voltage;       // supply voltage measured by the hips [V]
  float hip_current;       // highest motor current of the two hips [A]
  const char *hip_fault;   // why the hips stopped holding, empty if they did not

  bool ready() const { return !initializing && wheel1_ok && wheel2_ok && imu_ok && hips_ok; }
};

struct ControllerState {
  float lx = 0, ly = 0;        // left stick (L3), -1.0 to 1.0
  float rx = 0, ry = 0;        // right stick (R3), -1.0 to 1.0
  uint8_t l2 = 0, r2 = 0;      // analog triggers, 0 to 255
  bool l1 = false, r1 = false;
  bool triangleBtn = false, circleBtn = false, crossBtn = false, squareBtn = false;
  bool dpadUp = false, dpadDown = false, dpadLeft = false, dpadRight = false;
  bool raiseBeyondMax = false;    // from the calibration page
  unsigned long lastUpdate = 0;   // millis() of the last message received
};
