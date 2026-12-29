// Two-wheeled bipedal robot: main firmware (ESP32-S3).
//
// Core 1: loop(), only the wheel control (FOC), as fast as possible.
// Core 0: control_task(), every 10 ms: IMU, balance, hip motors, phone. Wi-Fi runs there too.
//
// The hip motors hold the position the legs have at startup.

#include <Arduino.h>
#include "imu.h"
#include "web_controller.h"
#include "wheel_motor.h"
#include "hip_motor.h"
#include "pid.h"

const uint32_t CONTROL_PERIOD_MS = 10;      // 100 Hz
const float JOYSTICK_MAX_SPEED = 3.0f;      // wheel speed at full stick [rad/s]
const float TURN_MAX_SPEED = 3.0f;          // added to one wheel, removed from the other [rad/s]

RobotStatus status = {};

// Everything that can fail, at startup and when the phone asks for it. The Wi-Fi stays on.
void initialize() {
  status.initializing = true;
  web_controller_send_status(balance_gains(), status);

  wheel_motor_enable(false);
  wheel_motor_align();
  status.imu_ok = imu_init();   // keep the robot still
  hip_motor_init();             // last, so the hips get their commands right after

  status.initializing = false;
}

void update_status() {
  static uint32_t last_time = millis();
  static uint32_t last_passes = 0;
  uint32_t now = millis();
  uint32_t passes = wheel_motor_passes();
  if (now > last_time)
    status.foc_rate = (uint64_t)(passes - last_passes) * 1000 / (now - last_time);
  last_time = now;
  last_passes = passes;

  web_controller_send_status(balance_gains(), status);
}

void balance() {
  IMUData imu = imu_read();
  status.pitch = imu.pitch;
  status.wheel_speed = wheel_speed();

  float cmd = status.command = balance_update(
    imu.pitch,
    imu.pitch_rate,
    status.wheel_speed,
    -controller.ly * JOYSTICK_MAX_SPEED   // a negative speed drives forward
  );

  // Right stick to the right: the left wheel goes faster, the right wheel slower.
  // The average speed does not change, so turning does not disturb the balance loops.
  float turn = controller.rx * TURN_MAX_SPEED;
  wheel_motor_setSpeed(cmd - turn, cmd + turn);

  // When stopped, the motors are off. A speed target of 0 would
  // still make them push, draw current and heat up.
  wheel_motor_enable(balance_active());
}

void control_task(void *) {
  initialize();
  TickType_t last_wake = xTaskGetTickCount();

  while (true) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

    hip_motor_move();

    // START, STOP, INIT and gain changes, from the serial port or the phone
    bool changed = balance_serial();
    char command[COMMAND_SIZE];
    while (web_controller_command(command)) {
      if (strcmp(command, "INIT") == 0) {
        if (!balance_gains().running) {
          initialize();
          last_wake = xTaskGetTickCount();
        }
      } else {
        balance_command(command);
      }
      changed = true;
    }

    // Without the hips, the legs would give way. Without a wheel or the IMU, the robot cannot balance.
    // No START, and STOP if it happens while balancing.
    bool was_ready = status.ready();
    hip_motor_status(status);
    status.wheel1_ok = wheel_motor_ready(1);
    status.wheel2_ok = wheel_motor_ready(2);
    if (!status.ready() && balance_gains().running)
      balance_command("STOP");

    if (status.imu_ok)
      balance();

    // Releases the joystick if the phone disconnects
    watchdog();

    // The phone gets every change at once, and the measurements twice per second
    static uint32_t last_status = 0;
    changed |= web_controller_connected();
    if (changed || status.ready() != was_ready || millis() - last_status >= 500) {
      last_status = millis();
      update_status();
    }
  }
}

void setup() {
  Serial.begin(115200);

  // Gives a computer 3 s to open the serial port, then starts without it
  while (!Serial && millis() < 3000)
    delay(10);

  wheel_motor_init();
  balance_init();
  web_controller_init(false);

  xTaskCreatePinnedToCore(control_task, "control", 10240, nullptr, 5, nullptr, 0);

  // Above the web server (10), so that nothing interrupts the wheel control
  vTaskPrioritySet(nullptr, 20);
}

void loop() {
  wheel_motor_move();
}
