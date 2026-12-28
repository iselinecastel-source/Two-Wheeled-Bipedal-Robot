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

bool motors_ready = false;
bool motors_on = false;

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

  if (!driver.init()) {
    Serial.println("Driver init failed for motor 1!");
    return;
  }

  if (!driver2.init()) {
    Serial.println("Driver init failed for motor 2!");
    return;
  }

  motor.linkDriver(&driver);
  motor2.linkDriver(&driver2);

  // Motors
  // Low limit on purpose: a blocked motor turns almost all its power into heat
  motor.voltage_limit = 6;           // [V]
  motor2.voltage_limit = 6;
  motor.voltage_sensor_align = 3;    // [V]
  motor2.voltage_sensor_align = 3;
  // [A] Not applied by SimpleFOC in voltage mode, the default torque mode used here
  motor.current_limit = 1;
  motor2.current_limit = 1;

  motor.controller = MotionControlType::velocity;
  motor2.controller = MotionControlType::velocity;

  // Align the sensors and start FOC (the wheels move slightly here)
  if (!motor.init()) {
    Serial.println("Motor init failed for motor 1!");
    return;
  }
  if (!motor.initFOC()) {
    Serial.println("FOC init failed for motor 1!");
    return;
  }

  if (!motor2.init()) {
    Serial.println("Motor init failed for motor 2!");
    return;
  }
  if (!motor2.initFOC()) {
    Serial.println("FOC init failed for motor 2!");
    return;
  }

  motors_ready = true;
  motors_on = true;

  _delay(1000);
}

void wheel_motor_enable(bool on) {
  if (!motors_ready || on == motors_on)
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
