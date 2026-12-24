// Hip motors: two ODrive controllers on the CAN bus. Holds the position read at startup.
// Not called from Main.ino yet.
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

void hip_motor_init() {

  // Wait for up to 3 seconds for the serial port to be opened on the PC side.
  // If no PC connects, continue anyway.
  for (int i = 0; i < 30 && !Serial; ++i) {
    delay(100);
  }
  delay(200);

  Serial.println("Starting ODriveCAN demo");

  // Register callbacks for the heartbeat and encoder feedback messages
  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  odrv1.onFeedback(onFeedback, &odrv1_user_data);
  odrv1.onStatus(onHeartbeat, &odrv1_user_data);

  // Configure and start the CAN bus
  if (!setupCan()) {
    Serial.println("CAN failed to initialize: reset required");
    while (true); // spin indefinitely
  }

  Serial.println("Waiting for ODrive...");
  while (
      !odrv0_user_data.received_heartbeat ||
      !odrv1_user_data.received_heartbeat
  ) {
      pumpEvents(can_intf);
  }

  Serial.println("found ODrive");

  // request bus voltage and current (1sec timeout)
  Serial.println("attempting to read bus voltage and current");
  Get_Bus_Voltage_Current_msg_t vbus;
  if (!odrv0.request(vbus, 1000)) {
    Serial.println("vbus request failed!");
    while (true); // spin indefinitely
  }

  Serial.print("DC voltage [V]: ");
  Serial.println(vbus.Bus_Voltage);
  Serial.print("DC current [A]: ");
  Serial.println(vbus.Bus_Current);

  Serial.println("Enabling closed loop control...");
  while (
      odrv0_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL ||
      odrv1_user_data.last_heartbeat.Axis_State != ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL
  ) {

      odrv0.clearErrors();
      odrv1.clearErrors();

      delay(1);

      odrv0.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);
      odrv1.setState(ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL);

      for (int i = 0; i < 15; ++i) {
          delay(10);
          pumpEvents(can_intf);
      }
  }

  Serial.println("ODrive running!");
}

void hip_motor_move() {
  pumpEvents(can_intf);

  static bool locked = false;
  static float hold0 = 0;
  static float hold1 = 0;

  // Capture the current position once
  if (!locked && odrv0_user_data.received_feedback && odrv1_user_data.received_feedback) {

    hold0 = odrv0_user_data.last_feedback.Pos_Estimate;
    hold1 = odrv1_user_data.last_feedback.Pos_Estimate;

    locked = true;
  }

  // Hold that position
  if (locked) {
    odrv0.setPosition(hold0);
    odrv1.setPosition(hold1);
  }

  // Print the feedback
  if (odrv0_user_data.received_feedback) {
    odrv0_user_data.received_feedback = false;
    Serial.print("M1:");
    Serial.print(odrv0_user_data.last_feedback.Pos_Estimate);
    Serial.print(",");
  }

  if (odrv1_user_data.received_feedback) {
    odrv1_user_data.received_feedback = false;
    Serial.print("M2:");
    Serial.println(odrv1_user_data.last_feedback.Pos_Estimate);
  }
}
