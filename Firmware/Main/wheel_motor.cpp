// Wheel motors: SimpleFOC velocity control with AS5048 magnetic encoders over SPI.

#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include "wheel_motor.h"
#include "encoder.h"
#include "logger.h"

// 11 pole pairs
BLDCMotor motor = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);

// The two motors face opposite ways, so one of them is reversed.
// If both wheels drive away from the fall, swap the two signs.
const float WHEEL_1_DIRECTION = -1;
const float WHEEL_2_DIRECTION = 1;

// Voltage of the power supply [V]. It must match the real one BEFORE switching it on:
// at 24 V with 12 written here, the motors get twice the voltage set below.
const float SUPPLY_VOLTAGE = 24;

// Voltage of the wheel motors, which sets their force. A SimpleFOC Mini gives 2.5 A at most, and a motor of 5.6 ohm
// between two phases (2.8 ohm per phase) takes them at 7 V when its wheel is blocked. A blocked motor also turns
// almost all its power into heat, so the voltage goes down when the average heat of the last 20 s is too high.
const float MAX_VOLTAGE = 7;            // [V]
const float HOT_VOLTAGE = 4;            // never lower [V]
const float PHASE_RESISTANCE = 2.8f;    // [ohm]
const float BACK_EMF = 0.039f;          // from the no-load speed of the motor [V per rad/s]
const float HEAT_ALLOWED = 10;          // the voltage goes down above this [W]
const float HEAT_TIME = 20;             // [s]

// PWM pins A, B, C (and the enable pin for driver 2)
BLDCDriver3PWM driver = BLDCDriver3PWM(37, 38, 39);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(46, 9, 10, 11);

WheelEncoder sensor(4);    // chip select pin
WheelEncoder sensor2(15);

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
static volatile uint32_t slowest_pass = 0;   // [us]

// Magnet strength of the two encoders, for the logs
static uint16_t gain1 = 0, magnitude1 = 0, gain2 = 0, magnitude2 = 0;
static volatile bool magnets_wanted = false;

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
  motor.voltage_limit = MAX_VOLTAGE;
  motor2.voltage_limit = MAX_VOLTAGE;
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

// Called 1000 times per second. The driver does not measure the current, so it is estimated.
static void limit_heat(BLDCMotor &motor, bool on, float &heat) {
  float current = on ? (motor.voltage.q - BACK_EMF * motor.shaft_velocity) / PHASE_RESISTANCE : 0;
  heat += (1.5f * PHASE_RESISTANCE * current * current - heat) * 0.001f / HEAT_TIME;
  motor.updateVoltageLimit(constrain(MAX_VOLTAGE - 0.5f * (heat - HEAT_ALLOWED), HOT_VOLTAGE, MAX_VOLTAGE));
}

void wheel_motor_move() {
  static bool on = false;

  static uint32_t last_pass = micros();
  uint32_t now = micros();
  if (now - last_pass > slowest_pass)
    slowest_pass = now - last_pass;
  last_pass = now;

  // Only while the wheels are off, because it takes a few passes of time
  if (magnets_wanted && !on) {
    sensor.read_magnet(gain1, magnitude1);
    sensor2.read_magnet(gain2, magnitude2);
    magnets_wanted = false;
  }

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

  // Without its encoder, a motor would push in a fixed direction and heat up
  if (sensor.lost()) wheel1_ok = false;
  if (sensor2.lost()) wheel2_ok = false;
  if (!wheel1_ok || !wheel2_ok) {
    motor.disable();
    motor2.disable();
    on = false;
  }

  // 1000 times per second. For the log, only when record.py asks for it: vibrations are too fast for the 100 Hz log
  static uint32_t last_log = 0;
  if (now - last_log >= 1000) {
    last_log = now;
    static float heat1 = 0, heat2 = 0;   // [W]
    limit_heat(motor, on, heat1);
    limit_heat(motor2, on, heat2);
    LogWheels log;
    log.wheel1_angle_rad = motor.shaft_angle;
    log.wheel1_speed_rads = motor.shaft_velocity;
    log.wheel1_target_rads = motor.target;
    log.wheel1_voltage_v = motor.voltage.q;
    log.wheel2_angle_rad = motor2.shaft_angle;
    log.wheel2_speed_rads = motor2.shaft_velocity;
    log.wheel2_target_rads = motor2.target;
    log.wheel2_voltage_v = motor2.voltage.q;
    log_wheels(log);
  }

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

void wheel_motor_log(LogFast &log) {
  log.wheel1_pos_rad = WHEEL_1_DIRECTION * motor.shaft_angle;
  log.wheel1_speed_rads = WHEEL_1_DIRECTION * motor.shaft_velocity;
  log.wheel1_target_rads = WHEEL_1_DIRECTION * speed1_wanted;
  log.wheel1_voltage_v = WHEEL_1_DIRECTION * motor.voltage.q;
  log.wheel2_pos_rad = WHEEL_2_DIRECTION * motor2.shaft_angle;
  log.wheel2_speed_rads = WHEEL_2_DIRECTION * motor2.shaft_velocity;
  log.wheel2_target_rads = WHEEL_2_DIRECTION * speed2_wanted;
  log.wheel2_voltage_v = WHEEL_2_DIRECTION * motor2.voltage.q;
  log.wheels_speed_rads = measured_speed;
}

void wheel_motor_log(LogSlow &log) {
  log.wheel_loop_slowest_us = slowest_pass;
  slowest_pass = 0;
  log.encoder1_gain = gain1;
  log.encoder1_magnitude = magnitude1;
  log.encoder2_gain = gain2;
  log.encoder2_magnitude = magnitude2;
  log.encoder1_errors = sensor.errors();
  log.encoder2_errors = sensor2.errors();
  magnets_wanted = true;   // for the next time
}
