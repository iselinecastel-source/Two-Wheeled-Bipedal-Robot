// Hip motors: two ODrive controllers on the CAN bus. Holds the position read at startup.
//
// Based on the CAN example of the ODriveArduino library (MIT License, ODrive Robotics Inc.),
// reduced to the ESP32 TWAI interface.
// https://docs.odriverobotics.com/v/latest/guides/arduino-can-guide.html

#include <Arduino.h>
#include "ODriveCAN.h"
#include "hip_motor.h"
#include "driver/twai.h"
#include "ODriveESP32TWAI.hpp"

// CAN bus baudrate. Make sure this matches for every device on the bus
#define CAN_BAUDRATE 500000

// ODrive node IDs
#define ODRV0_NODE_ID 1
#define ODRV1_NODE_ID 2

// Pins used to connect to CAN bus transceiver
#define ESP32_TWAI_TX_PIN 43
#define ESP32_TWAI_RX_PIN 44

ESP32TWAIIntf can_intf;

bool setupCan() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)ESP32_TWAI_TX_PIN,
        (gpio_num_t)ESP32_TWAI_RX_PIN,
        TWAI_MODE_NORMAL
    );

    twai_timing_config_t t_config;
    switch (CAN_BAUDRATE) {
        case 1000000: t_config = TWAI_TIMING_CONFIG_1MBITS(); break;
        case 800000:  t_config = TWAI_TIMING_CONFIG_800KBITS(); break;
        case 500000:  t_config = TWAI_TIMING_CONFIG_500KBITS(); break;
        case 250000:  t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
        case 125000:  t_config = TWAI_TIMING_CONFIG_125KBITS(); break;
        case 100000:  t_config = TWAI_TIMING_CONFIG_100KBITS(); break;
        case 50000:   t_config = TWAI_TIMING_CONFIG_50KBITS(); break;
        case 25000:   t_config = TWAI_TIMING_CONFIG_25KBITS(); break;
        default:      t_config = TWAI_TIMING_CONFIG_250KBITS(); break;
    }

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        return false;
    }

    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        return false;
    }

    return true;
}

// Instantiate ODrive objects
ODriveCAN odrv0(wrap_can_intf(can_intf), ODRV0_NODE_ID); // Standard CAN message ID
ODriveCAN odrv1(wrap_can_intf(can_intf), ODRV1_NODE_ID);

ODriveCAN* odrives[] = {&odrv0, &odrv1}; // Make sure all ODriveCAN instances are accounted for here

struct ODriveUserData {
  Heartbeat_msg_t last_heartbeat;
  bool received_heartbeat = false;
  Get_Encoder_Estimates_msg_t last_feedback;
  bool received_feedback = false;
};

// Keep some application-specific user data for every ODrive.
ODriveUserData odrv0_user_data;
ODriveUserData odrv1_user_data;

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
  for (auto odrive: odrives) {
    onReceive(msg, *odrive);
  }
}

static float hold_position0;
static float hold_position1;
static bool holding = false;

// Reads the CAN messages until the condition is true. Returns false after the timeout.
template <typename Condition>
static bool wait_until(Condition condition, uint32_t timeout_ms) {
  uint32_t start = millis();
  while (!condition()) {
    if (millis() - start > timeout_ms)
      return false;
    pumpEvents(can_intf);
    delay(1);
  }
  return true;
}

static bool closed_loop() {
  return odrv0_user_data.last_heartbeat.Axis_State == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL &&
         odrv1_user_data.last_heartbeat.Axis_State == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL;
}

bool hip_motor_init() {
  // Register callbacks for the heartbeat and encoder feedback messages
  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  odrv1.onFeedback(onFeedback, &odrv1_user_data);
  odrv1.onStatus(onHeartbeat, &odrv1_user_data);

  if (!setupCan()) {
    Serial.println("Hip motors: CAN failed to start");
    return false;
  }

  if (!wait_until([] { return odrv0_user_data.received_heartbeat && odrv1_user_data.received_heartbeat; }, 5000)) {
    Serial.printf("Hip motors: no answer from%s%s\n",
                  odrv0_user_data.received_heartbeat ? "" : " 1",
                  odrv1_user_data.received_heartbeat ? "" : " 2");
    return false;
  }

  // Closed loop control, a few tries
  for (int i = 0; i < 20 && !closed_loop(); ++i) {
    odrv0.clearErrors();
    odrv1.clearErrors();
    delay(1);
    odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    odrv1.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
    wait_until(closed_loop, 150);
  }
  if (!closed_loop()) {
    Serial.println("Hip motors: closed loop control refused");
    return false;
  }

  // Hold the current position
  odrv0_user_data.received_feedback = false;
  odrv1_user_data.received_feedback = false;
  if (!wait_until([] { return odrv0_user_data.received_feedback && odrv1_user_data.received_feedback; }, 1000)) {
    Serial.println("Hip motors: no position received");
    return false;
  }
  hold_position0 = odrv0_user_data.last_feedback.Pos_Estimate;
  hold_position1 = odrv1_user_data.last_feedback.Pos_Estimate;
  holding = true;

  Serial.println("Hip motors: holding");
  return true;
}

void hip_motor_move() {
  if (!holding)
    return;

  pumpEvents(can_intf);

  // 100 Hz. Sending does not wait, so it does not slow the wheels down.
  static uint32_t last_send = 0;
  if (millis() - last_send >= 10) {
    last_send = millis();
    odrv0.setPosition(hold_position0);
    odrv1.setPosition(hold_position1);
  }
}

bool hip_motor_holding() {
  return holding && closed_loop();
}
