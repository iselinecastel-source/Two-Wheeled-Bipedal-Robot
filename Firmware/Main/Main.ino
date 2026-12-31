// Two-wheeled bipedal robot: main firmware (ESP32-S3).
//
// Core 1: loop(), only the wheel control (FOC), as fast as possible.
// Core 0: control_task(), every 10 ms: IMU, balance, hip motors, phone. Wi-Fi runs there too.
//         The logger sends its data when nothing else needs the core.
//
// The hip motors hold the position the legs have at startup. The arrows of the phone change the height.

#include <Arduino.h>
#include "imu.h"
#include "web_controller.h"
#include "wheel_motor.h"
#include "hip_motor.h"
#include "pid.h"
#include "zero_angle.h"
#include "level.h"
#include "settings.h"
#include "logger.h"
#include "black_box.h"
#include <esp_system.h>
#include <ArduinoJson.h>

const uint32_t CONTROL_PERIOD_MS = 10;      // 100 Hz
const float WHEEL_RADIUS = 0.0475f;         // [m]
const float MIN_HEIGHT_FOR_LEVEL = 10;      // lower, the legs rest on their stops [%]
const float MAX_SIDE_LEAN = 10;             // with the L2 or R2 slider at its maximum [deg]
const uint32_t HOLD_TIME = 300;             // an arrow pressed longer than this is held [ms]
const float TURN_MAX_SPEED = 3.0f;          // added to one wheel, removed from the other [rad/s]

RobotStatus status = {};
IMUData imu = {};

// Everything that can fail, at startup and when the phone asks for it. The Wi-Fi stays on.
void initialize() {
  status.initializing = true;
  log_event("Initialization");
  web_controller_send_status(balance_gains(), status);

  wheel_motor_enable(false);
  hip_motor_init();             // first: the legs lock at the height they have now
  wheel_motor_align();
  status.imu_ok = imu_init();   // keep the robot still

  status.initializing = false;
  char text[96];
  snprintf(text, sizeof(text), "Initialization finished: hips %s, wheel 1 %s, wheel 2 %s, IMU %s",
           hip_motor_holding() ? "ok" : "FAILED", wheel_motor_ready(1) ? "ok" : "FAILED",
           wheel_motor_ready(2) ? "ok" : "FAILED", status.imu_ok ? "ok" : "FAILED");
  log_event(text);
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

// Wheel speed asked by the left stick [rad/s]. A negative speed drives forward.
float joystick_speed() {
  return -controller.ly * balance_gains().max_speed / 3.6f / WHEEL_RADIUS;
}

// Side tilt asked by the sliders [deg]: L2 makes the left leg shorter, R2 the right one. Leg 1 is on the left.
float side_lean() {
  return (controller.r2 - controller.l2) / 255.0f * MAX_SIDE_LEAN;
}

void balance() {
  imu = imu_read(balance_active());
  status.pitch = imu.pitch;
  status.wheel_speed = wheel_speed();

  float cmd = status.command = balance_update(
    imu.pitch,
    imu.pitch_rate,
    status.wheel_speed,
    joystick_speed(),
    status.height
  );

  // Right stick to the right: the left wheel goes faster, the right wheel slower.
  // The average speed does not change, so turning does not disturb the balance loops.
  float turn = controller.rx * TURN_MAX_SPEED;
  wheel_motor_setSpeed(cmd - turn, cmd + turn);

  // Side level: one leg longer than the other. The zero is measured with equal legs, so it waits for them.
  Gains gains = settings_gains(status.height);
  bool level_on = balance_active() && hip_motor_target_height() > MIN_HEIGHT_FOR_LEVEL;
  status.roll = imu.roll;
  status.level_difference = level_update(imu.roll, imu.roll_rate, side_lean(), gains.RP, gains.RI, gains.RD, level_on, balance_waiting(),
                                         balance_zero_progress());
  hip_motor_set_difference(status.level_difference);
  if (balance_zero_progress() >= 0 && fabsf(status.level_difference) > 0.002f)
    balance_command("ZERO");   // starts again

  // When stopped, the motors are off. A speed target of 0 would
  // still make them push, draw current and heat up.
  wheel_motor_enable(balance_active());
}

// Description of the test, saved in info.json
void send_info() {
  JsonDocument doc;
  doc["firmware_built"] = __DATE__ " " __TIME__;
  doc["supply_voltage_setting"] = SUPPLY_VOLTAGE;

  BalanceGains gains = balance_gains();
  JsonObject g = doc["gains_at_start"].to<JsonObject>();
  g["AP"] = gains.Kp_angle;
  g["AI"] = gains.Ki_angle;
  g["AD"] = gains.Kd_angle;
  g["VP"] = gains.Kp_velocity;
  g["VI"] = gains.Ki_velocity;
  g["VD"] = gains.Kd_velocity;
  g["HS"] = settings_base().HS;
  g["RP"] = settings_base().RP;
  g["RI"] = settings_base().RI;
  g["RD"] = settings_base().RD;
  g["KM"] = gains.max_speed;
  g["LS"] = settings_leg_speed();

#define LOG_NAME(name) #name ","
  doc["fast_columns"] = FAST_FIELDS(LOG_NAME);
  doc["slow_columns"] = SLOW_FIELDS(LOG_NAME);
  doc["wheels_columns"] = WHEELS_FIELDS(LOG_NAME);
#undef LOG_NAME

  String json;
  serializeJson(doc, json);
  log_info(json);
}

void log_measurements(int32_t late_us) {
  // Without a recording, the black box keeps some of them. Not after a fall, to keep what happened before.
  bool recording = logger_active();
  bool moving = (balance_active() && fabsf(status.pitch) < 45) || hip_motor_moving();
  if (!recording && !black_box_wanted(moving))
    return;
  if (logger_info_wanted())
    send_info();

  LogFast fast;
  if (status.imu_ok) {
    fast.accel_x_mps2 = imu.ax;
    fast.accel_y_mps2 = imu.ay;
    fast.accel_z_mps2 = imu.az;
    fast.gyro_x_rads = imu.gx;
    fast.gyro_y_rads = imu.gy;
    fast.gyro_z_rads = imu.gz;
    fast.pitch_deg = imu.pitch;
    fast.pitch_from_accel_deg = imu.accel_pitch;
    fast.pitch_rate_degs = imu.pitch_rate;
    fast.roll_deg = imu.roll;
    fast.roll_rate_degs = imu.roll_rate;
    fast.level_turns = status.level_difference;
  }
  wheel_motor_log(fast);
  hip_motor_log(fast);

  BalanceTerms terms = balance_terms();
  fast.speed_p_deg = terms.speed_p;
  fast.speed_i_deg = terms.speed_i;
  fast.speed_d_deg = terms.speed_d;
  fast.balance_angle_deg = terms.balance_angle;
  fast.lean_target_deg = terms.lean_target;
  fast.angle_p_rads = terms.angle_p;
  fast.angle_i_rads = terms.angle_i;
  fast.angle_d_rads = terms.angle_d;
  fast.command_rads = status.command;
  fast.joystick_forward = controller.ly;
  fast.joystick_turn = controller.rx;
  fast.speed_target_rads = joystick_speed();
  fast.turn_rads = controller.rx * TURN_MAX_SPEED;

  BalanceGains gains = balance_gains();
  fast.gain_ap = gains.Kp_angle;
  fast.gain_ai = gains.Ki_angle;
  fast.gain_ad = gains.Kd_angle;
  fast.gain_vp = gains.Kp_velocity;
  fast.gain_vi = gains.Ki_velocity;
  fast.gain_vd = gains.Kd_velocity;
  fast.running = balance_active();
  fast.hip_load_a = hip_motor_load();
  fast.ready = status.ready();
  fast.control_late_us = late_us;
  if (recording)
    log_fast(fast);
  else
    black_box_fast(fast);

  static uint32_t last_slow = 0;
  static uint32_t last_passes = 0;
  uint32_t elapsed = millis() - last_slow;
  if (elapsed >= 1000) {
    uint32_t passes = wheel_motor_passes();
    LogSlow slow;
    if (last_slow != 0 && elapsed < 2000)
      slow.wheel_loop_hz = (passes - last_passes) * 1000.0f / elapsed;
    last_slow = millis();
    last_passes = passes;

    wheel_motor_log(slow);
    hip_motor_log(slow);
    if (status.imu_ok)
      slow.imu_temp_c = imu.temp;
    slow.esp32_temp_c = temperatureRead();
    slow.log_lines_lost = logger_lost_lines();
    slow.free_memory_bytes = ESP.getFreeHeap();
    if (recording)
      log_slow(slow);
    else
      black_box_slow(slow);
  }
}

// Arrows of the phone: a tap moves the legs by 1 % (commands UP and DOWN), holding one moves them continuously
void change_height() {
  static uint32_t released = 0;   // millis()
  // Above the maximum: only with the wheels stopped, to choose a new maximum
  bool beyond_max = controller.raiseBeyondMax && !balance_gains().running;
  int direction = (controller.dpadUp || beyond_max) - controller.dpadDown;
  if (direction == 0)
    released = millis();
  if (millis() - released < HOLD_TIME)
    direction = 0;

  bool phone_lost = controller.lastUpdate == 0 || (long)(millis() - controller.lastUpdate) > 500;
  if (phone_lost)
    hip_motor_stop();

  hip_motor_set_speed(settings_leg_speed());
  hip_motor_change_height(direction, beyond_max);
}

// Why the ESP32 started: an unexpected restart looks like a normal one from outside
const char *start_reason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "Start: power on";
    case ESP_RST_BROWNOUT: return "Start: SUPPLY VOLTAGE OF THE ESP32 TOO LOW";
    case ESP_RST_PANIC: return "Start: THE PROGRAM CRASHED";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "Start: THE PROGRAM WAS BLOCKED";
    default: return "Start: reset button, upload or USB";
  }
}

void control_task(void *) {
  initialize();
  TickType_t last_wake = xTaskGetTickCount();

  while (true) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));

    static uint32_t last_start = micros();
    uint32_t start = micros();
    int32_t late_us = start - last_start - CONTROL_PERIOD_MS * 1000;
    last_start = start;

    change_height();
    hip_motor_set_stiffness(settings_gains(status.height).HS);
    hip_motor_move();

    // Serial port: START, STOP, gain changes and the commands of the logger
    bool changed = false;
    while (Serial.available()) {
      String line = Serial.readStringUntil('\n');
      line.trim();
      if (!logger_command(line) && balance_serial(line)) {
        log_event(line.c_str());
        changed = true;
      }
    }

    // Phone: START, STOP, INIT and gain changes
    char command[COMMAND_SIZE];
    while (web_controller_command(command)) {
      if (strcmp(command, "UP") == 0 || strcmp(command, "DOWN") == 0) {
        hip_motor_step(command[0] == 'U' ? 1 : -1);
        continue;
      }
      log_event(command);
      if (strcmp(command, "INIT") == 0) {
        // First press: free the legs, to change their height. Second press: lock them and initialize.
        // If the legs are not held (after a problem), one press is enough.
        if (balance_gains().running) {
          // Refused: the robot would fall
        } else if (hip_motor_holding()) {
          hip_motor_release();
        } else {
          initialize();
          last_wake = xTaskGetTickCount();
        }
      } else if (strcmp(command, "HMAX") == 0) {
        // The calibrated heights are percentages of the maximum, so they are no longer valid
        if (!balance_gains().running && hip_motor_set_max_height())
          zero_angle_clear();
      } else if (command[0] == 'H' && command[1] != 'S') {
        hip_motor_go_to(atoi(command + 1));
      } else {
        if (strcmp(command, "STOP") == 0)
          hip_motor_stop();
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
    if (!status.ready() && balance_gains().running) {
      balance_command("STOP");
      log_event("STOP by the robot: a part is not ready");
      log_event(status.hip_fault);
    }

    if (status.imu_ok)
      balance();

    // Writing in the flash memory stops both cores for a moment: only when the motors are off
    if (!balance_active()) {
      settings_save();
      zero_angle_save();
      level_save();
      hip_motor_save_settings();
    }

    // Releases the joystick if the phone disconnects
    watchdog();

    // The phone gets every change at once, and the measurements twice per second
    static uint32_t last_status = 0;
    changed |= web_controller_connected();
    if (changed || status.ready() != was_ready || millis() - last_status >= 500) {
      last_status = millis();
      update_status();
    }

    log_measurements(late_us);
  }
}

void setup() {
  Serial.setTxBufferSize(8192);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(2);   // a computer that stops reading must not block the robot
  Serial.setTimeout(20);      // [ms] same for an incomplete command

  // Gives a computer 3 s to open the serial port, then starts without it
  while (!Serial && millis() < 3000)
    delay(10);

  wheel_motor_init();
  settings_load();
  zero_angle_load();
  level_load();
  hip_motor_load_settings();
  balance_init();
  web_controller_init(false);
  logger_init();
  log_event(start_reason());

  xTaskCreatePinnedToCore(control_task, "control", 10240, nullptr, 5, nullptr, 0);

  // Above the web server (10), so that nothing interrupts the wheel control
  vTaskPrioritySet(nullptr, 20);
}

void loop() {
  wheel_motor_move();
}
