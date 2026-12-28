// Wheel motors: SimpleFOC velocity control with AS5048 magnetic encoders over SPI.

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include "wheel_motor.h"

// 11 pole pairs
BLDCMotor motor = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);

// The two motors face opposite ways, so one of them is reversed.
// If both wheels drive away from the fall, swap the two signs.
const float WHEEL_1_DIRECTION = -1;
const float WHEEL_2_DIRECTION = 1;

// Voltage of the power supply [V]. It must match the real one BEFORE switching it on:
// at 24 V with 12 written here, the motors get twice the voltage set below.
const float SUPPLY_VOLTAGE = 12;

// PWM pins A, B, C (and the enable pin for driver 2)
BLDCDriver3PWM driver = BLDCDriver3PWM(37, 38, 39);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(46, 9, 10, 11);

// Chip select pins 4 and 15
MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, 4);
MagneticSensorSPI sensor2 = MagneticSensorSPI(AS5048_SPI, 15);

static bool wheel1_ok = false;
static bool wheel2_ok = false;
static bool motors_on = false;

// Aligns the encoder with the motor (the wheel moves slightly).
// With too much friction the wheel does not move and this fails, so each try pushes a bit harder.
static bool align(BLDCMotor &motor) {
  if (!motor.init())
    return false;

  for (float voltage = 3; voltage <= 5; voltage += 1) {
    motor.voltage_sensor_align = voltage;   // [V]
    motor.enable();                         // a failed try turns the driver off
    if (motor.initFOC())
      return true;
  }
  return false;
}

void wheel_motor_init() {
  SPI.begin(6, 7, 5);   // SCK, MISO, MOSI

  // Encoders
  sensor.init();
  sensor2.init();
  sensor.min_elapsed_time = 0.001;
  sensor2.min_elapsed_time = 0.001;
  motor.linkSensor(&sensor);
  motor2.linkSensor(&sensor2);

  // Drivers
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver2.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = 12;    // [V]
  driver2.voltage_limit = 12;

  bool driver1_ok = driver.init();
  bool driver2_ok = driver2.init();

  motor.linkDriver(&driver);
  motor2.linkDriver(&driver2);

  // Motors
  // Low limit on purpose: a blocked motor turns almost all its power into heat
  motor.voltage_limit = 6;           // [V]
  motor2.voltage_limit = 6;
  // [A] Not applied by SimpleFOC in voltage mode, the default torque mode used here
  motor.current_limit = 1;
  motor2.current_limit = 1;

  motor.controller = MotionControlType::velocity;
  motor2.controller = MotionControlType::velocity;

  wheel1_ok = driver1_ok && align(motor);
  wheel2_ok = driver2_ok && align(motor2);

  // Off until START. With only one wheel ready, both stay off.
  if (driver1_ok) motor.disable();
  if (driver2_ok) motor2.disable();

  _delay(1000);
}

bool wheel_motor_ready(int wheel) {
  return wheel == 1 ? wheel1_ok : wheel2_ok;
}

void wheel_motor_enable(bool on) {
  if (!wheel1_ok || !wheel2_ok || on == motors_on)
    return;

  if (on) {
    motor.enable();
    motor2.enable();
  } else {
    motor.disable();
    motor2.disable();
  }
  motors_on = on;
}

void wheel_motor_move() {
  motor.loopFOC();
  motor.move();

  motor2.loopFOC();
  motor2.move();
}

void wheel_motor_setSpeed(float leftSpeed, float rightSpeed) {
  motor.target = WHEEL_1_DIRECTION * leftSpeed;
  motor2.target = WHEEL_2_DIRECTION * rightSpeed;
}

float speed = 0;

float wheel_speed() {
  speed = (WHEEL_1_DIRECTION * motor.shaftVelocity() + WHEEL_2_DIRECTION * motor2.shaftVelocity()) / 2.0;
  return speed;
}
