// Two-wheeled bipedal robot: main firmware (ESP32-S3).
//
// The FOC loop runs on every pass of loop(). The balance loop runs every 10 ms (100 Hz).
// The hip motors hold the position the legs have at startup.

#include <Arduino.h>
#include "imu.h"
#include "web_controller.h"
#include "wheel_motor.h"
#include "hip_motor.h"
#include "pid.h"

const uint32_t BALANCE_PERIOD_US = 10000;   // 100 Hz
const float JOYSTICK_MAX_SPEED = 3.0f;      // wheel speed at full stick [rad/s]
const float TURN_MAX_SPEED = 3.0f;          // added to one wheel, removed from the other [rad/s]

IMUData imu;
float current_wheel_speed;
RobotStatus status;

void setup() {
  Serial.begin(115200);

  wheel_motor_init();
  imu_init(false);          // calibrates the gyro: keep the robot still
  balance_init();
  web_controller_init(false);
  hip_motor_init();         // last, so the hips get their commands right after
}

void loop() {
  // FOC must run as fast as possible
  wheel_motor_move();

  hip_motor_move();

  // START, STOP and gain changes, from the serial port or the phone
  bool changed = balance_serial();
  char command[COMMAND_SIZE];
  if (web_controller_command(command))
    changed |= balance_command(command);

  // Without the hips, the legs would give way. Without a wheel, the robot cannot balance.
  // No START, and STOP if it happens while balancing.
  bool was_ready = status.ready();
  status.hips_ok = hip_motor_holding();
  status.wheel1_ok = wheel_motor_ready(1);
  status.wheel2_ok = wheel_motor_ready(2);
  if (!status.ready() && balance_gains().running)
    balance_command("STOP");

  // The phone gets every change at once, and the measurements twice per second
  static uint32_t last_status = 0;
  if (changed || status.ready() != was_ready || web_controller_connected() || millis() - last_status >= 500) {
    last_status = millis();
    web_controller_send_status(balance_gains(), status);
  }

  static uint32_t lastBalance = micros();   // not 0: no catching up on the startup time

  if (micros() - lastBalance >= BALANCE_PERIOD_US) {
    lastBalance += BALANCE_PERIOD_US;

    imu = imu_read();
    current_wheel_speed = wheel_speed();

    status.pitch = imu.pitch;
    status.wheel_speed = current_wheel_speed;

    float cmd = status.command = balance_update(
      imu.pitch,
      imu.pitch_rate,
      current_wheel_speed,
      -controller.ly * JOYSTICK_MAX_SPEED   // a negative speed drives forward
    );

    // When stopped, the motors are off. A speed target of 0 would
    // still make them push, draw current and heat up.
    wheel_motor_enable(balance_active());

    // Right stick to the right: the left wheel goes faster, the right wheel slower.
    // The average speed does not change, so turning does not disturb the balance loops.
    float turn = controller.rx * TURN_MAX_SPEED;
    wheel_motor_setSpeed(cmd - turn, cmd + turn);
  }

  // Releases the joystick if the phone disconnects
  watchdog();
}
