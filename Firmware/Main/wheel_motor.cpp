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

static bool driver1_ok = false;
static bool driver2_ok = false;

// Exchanged between the two cores
static volatile bool wheel1_ok = false;
static volatile bool wheel2_ok = false;
static volatile bool align_wanted = false;
static volatile bool power_wanted = false;
static volatile float speed1_wanted = 0;
static volatile float speed2_wanted = 0;
static volatile float measured_speed = 0;
static volatile uint32_t passes = 0;

// Aligns the encoder with the motor (the wheel moves slightly).
// With too much friction the wheel does not move and this fails, so each try pushes a bit harder.
static bool align(BLDCMotor &motor) {
  if (!motor.init())
    return false;

  // Forget the previous alignment
  motor.sensor_direction = Direction::UNKNOWN;
  motor.zero_electric_angle = NOT_SET;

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

  driver1_ok = driver.init();
  driver2_ok = driver2.init();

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
}

void wheel_motor_align() {
  align_wanted = true;
  while (align_wanted)
    delay(10);
}

void wheel_motor_move() {
  static bool on = false;

  if (align_wanted) {
    wheel1_ok = driver1_ok && align(motor);
    wheel2_ok = driver2_ok && align(motor2);

    if (driver1_ok) motor.disable();
    if (driver2_ok) motor2.disable();
    on = false;
    align_wanted = false;
  }

  // With only one wheel ready, both stay off
  if (!wheel1_ok || !wheel2_ok) {
    measured_speed = 0;
    delay(1);
    return;
  }

  if (power_wanted != on) {
    on = !on;
    if (on) {
      motor.enable();
      motor2.enable();
    } else {
      motor.disable();
      motor2.disable();
    }
  }

  motor.loopFOC();
  motor.move(speed1_wanted);

  motor2.loopFOC();
  motor2.move(speed2_wanted);

  measured_speed = (WHEEL_1_DIRECTION * motor.shaft_velocity + WHEEL_2_DIRECTION * motor2.shaft_velocity) / 2;
  passes = passes + 1;
}

bool wheel_motor_ready(int wheel) {
  return wheel == 1 ? wheel1_ok : wheel2_ok;
}

void wheel_motor_enable(bool on) {
  power_wanted = on;
}

void wheel_motor_setSpeed(float leftSpeed, float rightSpeed) {
  speed1_wanted = WHEEL_1_DIRECTION * leftSpeed;
  speed2_wanted = WHEEL_2_DIRECTION * rightSpeed;
}

float wheel_speed() {
  return measured_speed;
}

uint32_t wheel_motor_passes() {
  return passes;
}
