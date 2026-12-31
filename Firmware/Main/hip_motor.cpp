// Hip motors: two ODrive controllers on the CAN bus. Holds the position read at startup,
// then moves both legs together from there.
//
// Based on the CAN example of the ODriveArduino library (MIT License, ODrive Robotics Inc.),
// reduced to the ESP32 TWAI interface.
// https://docs.odriverobotics.com/v/latest/guides/arduino-can-guide.html

#include <Arduino.h>
#include <Preferences.h>
#include "ODriveCAN.h"
#include "hip_motor.h"
#include "driver/twai.h"
#include "logger.h"

// The ODrive library sends its messages through this function, so that they can be logged
static esp_err_t logged_transmit(twai_message_t *message, TickType_t timeout) {
  esp_err_t result = twai_transmit(message, timeout);
  if (result == ESP_OK)
    log_can(true, message->identifier, message->rtr, message->data_length_code, message->rtr ? nullptr : message->data);
  return result;
}
#define twai_transmit logged_transmit
#include "ODriveESP32TWAI.hpp"
#undef twai_transmit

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

    // The defaults (5) are too small for the messages of 10 ms
    g_config.tx_queue_len = 16;
    g_config.rx_queue_len = 32;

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
  uint32_t last_heartbeat_time = 0;   // millis()
  Get_Error_msg_t last_error;
  bool received_error = false;
  float current = 0;                  // motor current [A]
  float current_target = NAN;         // [A]
  float torque = NAN, torque_target = NAN;   // [Nm]
  bool received_torque = false;
  float torque_per_amp = NAN;         // [Nm/A]
  float supply_voltage = NAN, supply_current = NAN;
  float driver_temperature = NAN, motor_temperature = NAN;
};

// Extreme values of the last 1 to 2 seconds, to know what happened just before a problem
struct Recent {
  float voltage_min = 99, current_max = 0;
};
static Recent recent, previous;


// Keep some application-specific user data for every ODrive.
ODriveUserData odrv0_user_data;
ODriveUserData odrv1_user_data;

// Called every time a Heartbeat message arrives from the ODrive
void onHeartbeat(Heartbeat_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_heartbeat = msg;
  odrv_user_data->received_heartbeat = true;
  odrv_user_data->last_heartbeat_time = millis();
}

// Called every time a feedback message arrives from the ODrive
void onFeedback(Get_Encoder_Estimates_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_feedback = msg;
  odrv_user_data->received_feedback = true;
}

void onBusVoltage(Get_Bus_Voltage_Current_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->supply_voltage = msg.Bus_Voltage;
  odrv_user_data->supply_current = msg.Bus_Current;
  recent.voltage_min = min(recent.voltage_min, msg.Bus_Voltage);
}

void onCurrent(Get_Iq_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->current = msg.Iq_Measured;
  odrv_user_data->current_target = msg.Iq_Setpoint;
  recent.current_max = max(recent.current_max, fabsf(msg.Iq_Measured));
}

void onTorques(Get_Torques_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->torque_target = msg.Torque_Target;
  odrv_user_data->torque = msg.Torque_Estimate;
  odrv_user_data->received_torque = true;
}

void onTemperature(Get_Temperature_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->driver_temperature = msg.FET_Temperature;
  odrv_user_data->motor_temperature = msg.Motor_Temperature;
}

void onError(Get_Error_msg_t& msg, void* user_data) {
  ODriveUserData* odrv_user_data = static_cast<ODriveUserData*>(user_data);
  odrv_user_data->last_error = msg;
  odrv_user_data->received_error = true;
}

// Called for every message that arrives on the CAN bus
void onCanMessage(const CanMsg& msg) {
  log_can(false, msg.id, false, msg.len, msg.buffer);
  for (auto odrive: odrives) {
    onReceive(msg, *odrive);
  }
}

// Position of the legs when they were locked, then the target [motor turns]. One turn of a leg = 8 motor turns.
static float start_position0, start_position1;
static float hold_position0;
static float hold_position1;

// The motors are mirrored: these directions push the robot up
const float HIP_UP_0 = -1, HIP_UP_1 = 1;
const float TRAVEL_LIMIT = 1.0f;    // the motors never go further to set the maximum height [motor turns], 45 deg
const float HAND_LIMIT = 2.0f;      // maximum height set by hand [motor turns], 90 deg
const float END_MARGIN = 0.045f;    // kept before the end of travel found by hand [motor turns], 2 deg
static float max_travel = 0.5f;     // 100 % of the height, set from the phone and saved [motor turns], 22.5 deg
const float ACCELERATION = 2;       // of the target [motor turns/s2]
const float SLOW_SPEED = 0.1f;      // above the maximum height, only used to set it [motor turns/s]
const float MAX_LAG = 0.35f;        // the target waits for a leg that is this far behind [motor turns]
const uint32_t BLOCKED_TIME = 2000;   // [ms]
const float MAX_CURRENT = 12;       // the rated current is 10.5 A [A]
const float BACK_OFF = 0.04f;       // when a leg is blocked [motor turns]
static float travel = 0;            // from the start position, average of the two legs [motor turns]
static float difference = 0;        // leg 1 minus leg 2, to keep the body level [motor turns]
static float leg_target[2] = {};    // from the start position [motor turns]
static float goal = 0;              // where the travel goes [motor turns]
static float speed = 0;             // of the travel [motor turns/s]
static float max_speed = 0.6f;      // chosen on the phone [motor turns/s]
static int blocked = 0;             // direction in which a leg was blocked, 0 = none
static uint32_t blocked_since = 0;  // millis()
static bool held = false;           // an arrow is held

// Gains of the PID inside the hip motors, found from the logs. Stiffness 1 = these gains.
const float POSITION_GAIN = 20;     // [turns/s per turn]
const float SPEED_GAIN = 0.75f;     // [A per turn/s]
const float SPEED_INTEGRAL = 2.5f;  // [A per turn]
static float stiffness = 1;         // multiplies SPEED_GAIN
static bool settings_unsaved = false;
static uint32_t last_movement = 0;   // millis()
static float load = 0;               // [A]
static bool holding = false;
static bool released = false;
static uint32_t holding_since = 0;   // millis()
static char fault[160] = "";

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

// Asks for a value without waiting: the answer arrives in its callback
template <typename Message>
static void ask(int node_id) {
  sendMsg(can_intf, (node_id << 5) | Message::cmd_id, 0, nullptr);
}

// Off, or silent for 1 s (no power, broken wire)
static bool is_holding(const ODriveUserData &data) {
  return data.last_heartbeat.Axis_State == ODriveAxisState::AXIS_STATE_CLOSED_LOOP_CONTROL &&
         millis() - data.last_heartbeat_time < 1000;
}

// Writes what each stopped hip says about it
static void describe_fault() {
  odrv0_user_data.received_error = false;
  odrv1_user_data.received_error = false;
  ask<Get_Error_msg_t>(ODRV0_NODE_ID);
  ask<Get_Error_msg_t>(ODRV1_NODE_ID);
  wait_until([] { return odrv0_user_data.received_error && odrv1_user_data.received_error; }, 50);

  int n = snprintf(fault, sizeof(fault), "After %lu s, min %.1f V, max %.1f A.",
                   (unsigned long)((millis() - holding_since) / 1000),
                   min(recent.voltage_min, previous.voltage_min),
                   max(recent.current_max, previous.current_max));

  const ODriveUserData *hips[] = {&odrv0_user_data, &odrv1_user_data};
  for (int i = 0; i < 2 && n < (int)sizeof(fault); i++) {
    const ODriveUserData &hip = *hips[i];
    if (is_holding(hip))
      continue;
    if (millis() - hip.last_heartbeat_time >= 1000)
      n += snprintf(fault + n, sizeof(fault) - n, " H%d silent", i + 1);
    else
      n += snprintf(fault + n, sizeof(fault) - n, " H%d state %u err %lX/%lX/%lX", i + 1,
                    (unsigned)hip.last_heartbeat.Axis_State,
                    (unsigned long)hip.last_heartbeat.Axis_Error,
                    hip.received_error ? (unsigned long)hip.last_error.Active_Errors : 0UL,
                    hip.received_error ? (unsigned long)hip.last_error.Disarm_Reason : 0UL);
  }
  Serial.printf("Hip motors stopped. %s\n", fault);
}

static bool torque_known() {
  return !isnan(odrv0_user_data.torque_per_amp) && !isnan(odrv1_user_data.torque_per_amp);
}

// Sends the gains to the motors. They are not saved there: without power, the motors go back to their own.
// Only the proportional part gets stiffer. The integral makes the legs overshoot when they start to move.
static void send_gains() {
  if (!torque_known())
    return;
  const ODriveUserData *hips[] = {&odrv0_user_data, &odrv1_user_data};
  for (int i = 0; i < 2; i++) {
    float torque_per_amp = hips[i]->torque_per_amp;
    odrives[i]->setPosGain(POSITION_GAIN);
    odrives[i]->setVelGains(SPEED_GAIN * torque_per_amp * stiffness, SPEED_INTEGRAL * torque_per_amp);
  }
}

// The motors want their gains in Nm, but only the current is known. They report their torque and their current,
// so the ratio between them is measured while the legs carry some weight, then saved.
struct Ratio {
  float xx = 0, xy = 0, yy = 0;
  int count = 0;

  void add(float x, float y) {
    if (!(fabsf(x) > 1) || isnan(y))   // too little current to compare
      return;
    xx += x * x;
    xy += x * y;
    yy += y * y;
    count++;
  }

  // NAN until there are enough values, or if they are not proportional
  float value() const {
    if (count < 100 || xy * xy < 0.9f * xx * yy)
      return NAN;
    float ratio = fabsf(xy / xx);
    return ratio > 0.01f && ratio < 20 ? ratio : NAN;
  }
};

static void measure_torque(ODriveUserData &hip) {
  static Ratio targets[2], measured[2];
  int i = &hip == &odrv0_user_data ? 0 : 1;
  if (!isnan(hip.torque_per_amp) || !hip.received_torque)
    return;
  hip.received_torque = false;
  targets[i].add(hip.current_target, hip.torque_target);
  measured[i].add(hip.current, hip.torque);
  hip.torque_per_amp = targets[i].value();
  if (isnan(hip.torque_per_amp))
    hip.torque_per_amp = measured[i].value();
  if (targets[i].count >= 100) targets[i] = Ratio();   // start again with new values
  if (measured[i].count >= 100) measured[i] = Ratio();
  if (isnan(hip.torque_per_amp))
    return;

  char text[48];
  snprintf(text, sizeof(text), "Hip motor %d: %.3f Nm per A", i + 1, hip.torque_per_amp);
  log_event(text);
  if (torque_known()) {
    settings_unsaved = true;
    send_gains();
  }
}

static void report(const char *text) {
  Serial.println(text);
  log_event(text);
}

// Also shown on the phone
static void report_failure(const char *text, const char *for_phone) {
  report(text);
  strlcpy(fault, for_phone, sizeof(fault));
}

bool hip_motor_init() {
  holding = false;
  released = false;
  fault[0] = 0;
  recent = previous = Recent();
  for (ODriveUserData *hip : {&odrv0_user_data, &odrv1_user_data}) {
    float torque_per_amp = hip->torque_per_amp;   // does not change
    *hip = ODriveUserData();
    hip->torque_per_amp = torque_per_amp;
  }

  odrv0.onBusVI(onBusVoltage, &odrv0_user_data);
  odrv1.onBusVI(onBusVoltage, &odrv1_user_data);
  odrv0.onTemperature(onTemperature, &odrv0_user_data);
  odrv1.onTemperature(onTemperature, &odrv1_user_data);
  odrv0.onCurrents(onCurrent, &odrv0_user_data);
  odrv1.onCurrents(onCurrent, &odrv1_user_data);
  odrv0.onTorques(onTorques, &odrv0_user_data);
  odrv1.onTorques(onTorques, &odrv1_user_data);
  odrv0.onError(onError, &odrv0_user_data);
  odrv1.onError(onError, &odrv1_user_data);

  // Restart the CAN driver after a first try
  twai_stop();
  twai_driver_uninstall();

  // Register callbacks for the heartbeat and encoder feedback messages
  odrv0.onFeedback(onFeedback, &odrv0_user_data);
  odrv0.onStatus(onHeartbeat, &odrv0_user_data);

  odrv1.onFeedback(onFeedback, &odrv1_user_data);
  odrv1.onStatus(onHeartbeat, &odrv1_user_data);

  if (!setupCan()) {
    report_failure("Hip motors: CAN failed to start", "the CAN bus does not start");
    return false;
  }

  if (!wait_until([] { return odrv0_user_data.received_heartbeat && odrv1_user_data.received_heartbeat; }, 5000)) {
    char text[48];
    snprintf(text, sizeof(text), "Hip motors: no answer from%s%s",
             odrv0_user_data.received_heartbeat ? "" : " 1",
             odrv1_user_data.received_heartbeat ? "" : " 2");
    char for_phone[96];
    snprintf(for_phone, sizeof(for_phone), "no answer from motor%s%s: 24 V supply or CAN cable?",
             odrv0_user_data.received_heartbeat ? "" : " 1",
             odrv1_user_data.received_heartbeat ? "" : " 2");
    report_failure(text, for_phone);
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
    report("Hip motors: closed loop control refused");
    describe_fault();
    log_event(fault);
    return false;
  }

  // Hold the current position
  odrv0_user_data.received_feedback = false;
  odrv1_user_data.received_feedback = false;
  if (!wait_until([] { return odrv0_user_data.received_feedback && odrv1_user_data.received_feedback; }, 1000)) {
    report_failure("Hip motors: no position received", "no position received");
    return false;
  }
  hold_position0 = start_position0 = odrv0_user_data.last_feedback.Pos_Estimate;
  hold_position1 = start_position1 = odrv1_user_data.last_feedback.Pos_Estimate;
  travel = difference = goal = speed = 0;
  leg_target[0] = leg_target[1] = 0;
  send_gains();
  holding = true;
  holding_since = millis();

  report("Hip motors: holding");
  return true;
}

void hip_motor_release() {
  holding = false;
  released = true;
  fault[0] = 0;
  odrv0.setState(ODriveAxisState::AXIS_STATE_IDLE);
  odrv1.setState(ODriveAxisState::AXIS_STATE_IDLE);
}

// How far each leg really is from the start [motor turns]
static float travel_of_leg(int leg) {
  if (leg == 0)
    return (odrv0_user_data.last_feedback.Pos_Estimate - start_position0) * HIP_UP_0;
  return (odrv1_user_data.last_feedback.Pos_Estimate - start_position1) * HIP_UP_1;
}

float hip_motor_max_difference() {
  return max_travel;
}

float hip_motor_difference() {
  return travel_of_leg(0) - travel_of_leg(1);
}

void hip_motor_set_difference(float turns) {
  difference = turns;
}

// One leg gets half of the difference more, the other half less. At the ends of the travel, both move a little
// so that neither goes too far.
static void update_leg_targets() {
  float highest = max(max_travel, travel);
  float gap = min(fabsf(difference), highest);
  float shorter = constrain(travel - gap / 2, 0.0f, highest - gap);
  leg_target[0] = difference > 0 ? shorter + gap : shorter;
  leg_target[1] = difference > 0 ? shorter : shorter + gap;
}

// Position sent to a motor, from the start position [motor turns]. The PID of the motor needs a large error to make
// the force that frees a stuck leg, and the other leg goes up alone in the meantime. So while the height changes,
// the position sent is further than the target, by as much as the leg is late.
static float position_to_send(int leg) {
  const float MAX_EXTRA = 0.3f;   // [motor turns]
  const float STEP = 0.02f;       // every 0.01 s [motor turns]
  static float extra[2] = {};
  float wanted = speed != 0 ? constrain(leg_target[leg] - travel_of_leg(leg), -MAX_EXTRA, MAX_EXTRA) : 0;
  extra[leg] += constrain(wanted - extra[leg], -STEP, STEP);
  return leg_target[leg] + extra[leg];
}

void hip_motor_set_speed(float percent_per_second) {
  max_speed = percent_per_second / 100 * max_travel;
}

void hip_motor_go_to(float percent) {
  goal = constrain(percent, 0.0f, 100.0f) / 100 * max_travel;
  blocked = 0;
  held = false;
}

void hip_motor_step(int percent) {
  hip_motor_go_to(roundf(100 * goal / max_travel) + percent);
}

void hip_motor_stop() {
  goal = travel + speed * fabsf(speed) / (2 * ACCELERATION);   // the distance needed to slow down
}

int hip_motor_direction() {
  return goal > travel ? 1 : goal < travel ? -1 : 0;
}

void hip_motor_change_height(int direction, bool beyond_max) {
  static uint32_t last_progress = 0;   // millis()
  static int last_direction = 1;
  static int strong_count = 0;
  if (!holding) {
    blocked = 0;
    held = false;
    return;
  }

  // After a blocked leg, an arrow must be released before it works again in the same direction
  if (direction == -blocked || (direction != blocked && millis() - blocked_since > 2000))
    blocked = 0;
  bool hold = direction != 0 && direction != blocked;
  float highest = max(beyond_max ? TRAVEL_LIMIT : max_travel, travel);
  if (hold)
    goal = direction > 0 ? highest : 0;
  else if (held)
    hip_motor_stop();
  held = hold;
  goal = constrain(goal, 0.0f, highest);

  int moving = hip_motor_direction();
  if (moving != 0)
    last_direction = moving;
  float behind0 = (leg_target[0] - travel_of_leg(0)) * last_direction;
  float behind1 = (leg_target[1] - travel_of_leg(1)) * last_direction;
  float behind = max(behind0, behind1);
  if (moving == 0 || behind < MAX_LAG)
    last_progress = millis();

  // Too much force for 0.1 s without reaching the target, also after the movement
  bool strong = max(fabsf(odrv0_user_data.current), fabsf(odrv1_user_data.current)) > MAX_CURRENT;
  strong_count = strong && behind > MAX_LAG / 4 ? strong_count + 1 : 0;

  if (strong_count > 10 || millis() - last_progress > BLOCKED_TIME) {
    // Both legs go back a little further than the blocked one, so that its PID releases the force
    int leg = behind0 > behind1 ? 0 : 1;
    travel = constrain(travel + travel_of_leg(leg) - leg_target[leg] - last_direction * BACK_OFF, 0.0f, highest);
    goal = travel;
    speed = 0;
    blocked = last_direction;
    blocked_since = last_progress = millis();
    strong_count = 0;
    log_event("A leg is blocked");
  } else {
    // Speeds up, then slows down before the goal. When a leg is late, the target waits: the PID of the motor
    // needs time to build its force. When the legs move slowly, they stick and jump, one after the other, and
    // the robot sways.
    float distance = goal - travel;
    float fastest = min(travel > max_travel || beyond_max ? SLOW_SPEED : max_speed, sqrtf(2 * ACCELERATION * fabsf(distance)));
    float wanted = behind < MAX_LAG ? copysignf(fastest, distance) : 0;
    const float STEP = ACCELERATION * 0.01f;       // called every 0.01 s
    speed += constrain(wanted - speed, -STEP, STEP);
    travel += speed * 0.01f;
    if (fabsf(goal - travel) < 0.0005f && fabsf(speed) < 2 * STEP) {
      travel = goal;
      speed = 0;
    }
    travel = constrain(travel, 0.0f, highest);
    if (speed != 0)
      last_movement = millis();
  }

  update_leg_targets();
  hold_position0 = start_position0 + HIP_UP_0 * position_to_send(0);
  hold_position1 = start_position1 + HIP_UP_1 * position_to_send(1);
}

bool hip_motor_set_max_height() {
  float chosen;
  if (holding)
    chosen = travel;
  else if (released)   // legs moved by hand: the shorter of the two, a little before the end of travel
    chosen = min(travel_of_leg(0), travel_of_leg(1)) - END_MARGIN;
  else
    return false;
  if (!(chosen >= 0.1f && chosen <= HAND_LIMIT))
    return false;
  max_travel = chosen;
  settings_unsaved = true;
  return true;
}

void hip_motor_save_settings() {
  if (!settings_unsaved)
    return;
  settings_unsaved = false;
  Preferences memory;
  memory.begin("robot", false);
  memory.putFloat("max_travel", max_travel);
  if (torque_known()) {
    memory.putFloat("torque1", odrv0_user_data.torque_per_amp);
    memory.putFloat("torque2", odrv1_user_data.torque_per_amp);
  }
  memory.end();
}

void hip_motor_load_settings() {
  Preferences memory;
  memory.begin("robot", true);
  max_travel = constrain(memory.getFloat("max_travel", max_travel), 0.1f, HAND_LIMIT);
  odrv0_user_data.torque_per_amp = memory.getFloat("torque1", NAN);
  odrv1_user_data.torque_per_amp = memory.getFloat("torque2", NAN);
  memory.end();
}

float hip_motor_height() {
  return 50 * (travel_of_leg(0) + travel_of_leg(1)) / max_travel;
}

float hip_motor_target_height() {
  return 100 * travel / max_travel;
}

float hip_motor_load() {
  return load;
}

bool hip_motor_moving() {
  return millis() - last_movement < 1000;
}

void hip_motor_set_stiffness(float wanted) {
  static uint32_t last_sent = 0;
  if (fabsf(wanted - stiffness) < 0.02f || millis() - last_sent < 100)
    return;
  last_sent = millis();
  stiffness = wanted;
  send_gains();
}

void hip_motor_move() {
  pumpEvents(can_intf);

  // Not called for a while (initialization of the other parts): the heartbeats were missed, not lost
  static uint32_t last_call = 0;
  if (millis() - last_call > 500) {
    odrv0_user_data.last_heartbeat_time = millis();
    odrv1_user_data.last_heartbeat_time = millis();
  }
  last_call = millis();

  if (holding && (!is_holding(odrv0_user_data) || !is_holding(odrv1_user_data))) {
    describe_fault();
    holding = false;
  }

  // Sending does not wait
  if (holding) {
    odrv0.setPosition(hold_position0);
    odrv1.setPosition(hold_position1);
  }

  // Also after a problem, for the logs
  ask<Get_Bus_Voltage_Current_msg_t>(ODRV0_NODE_ID);
  ask<Get_Bus_Voltage_Current_msg_t>(ODRV1_NODE_ID);
  ask<Get_Iq_msg_t>(ODRV0_NODE_ID);
  ask<Get_Iq_msg_t>(ODRV1_NODE_ID);
  float pushing_up = (HIP_UP_0 * odrv0_user_data.current + HIP_UP_1 * odrv1_user_data.current) / 2;
  load += 0.1f * (pushing_up - load);   // 0.1 s
  measure_torque(odrv0_user_data);
  measure_torque(odrv1_user_data);
  if (!torque_known()) {
    ask<Get_Torques_msg_t>(ODRV0_NODE_ID);
    ask<Get_Torques_msg_t>(ODRV1_NODE_ID);
  }

  static uint32_t last_second = 0;
  if (millis() - last_second >= 1000) {
    last_second = millis();
    previous = recent;
    recent = Recent();
    if (holding)
      send_gains();   // again every second, in case a message was lost
    ask<Get_Temperature_msg_t>(ODRV0_NODE_ID);
    ask<Get_Temperature_msg_t>(ODRV1_NODE_ID);
  }
}

bool hip_motor_holding() {
  return holding;
}

void hip_motor_status(RobotStatus &status) {
  status.hips_ok = holding;
  status.hips_released = released;
  status.height = hip_motor_height();
  status.max_leg_angle = max_travel * 360 / 8;
  status.leg1_angle = travel_of_leg(0) * 360 / 8;
  status.leg2_angle = travel_of_leg(1) * 360 / 8;
  status.legs_blocked = blocked != 0;
  status.hip_stiffness = torque_known() ? stiffness : NAN;
  status.hip_voltage = odrv0_user_data.supply_voltage;
  status.hip_current = max(fabsf(odrv0_user_data.current), fabsf(odrv1_user_data.current));
  status.hip_fault = fault;
}

void hip_motor_log(LogFast &log) {
  const ODriveUserData &hip1 = odrv0_user_data;
  const ODriveUserData &hip2 = odrv1_user_data;

  if (hip1.received_feedback) {
    log.hip1_pos_turns = hip1.last_feedback.Pos_Estimate;
    log.hip1_speed_turns_s = hip1.last_feedback.Vel_Estimate;
  }
  if (hip2.received_feedback) {
    log.hip2_pos_turns = hip2.last_feedback.Pos_Estimate;
    log.hip2_speed_turns_s = hip2.last_feedback.Vel_Estimate;
  }
  log.hip_stiffness = torque_known() ? stiffness : NAN;
  if (holding) {
    log.height_pct = hip_motor_height();
    log.hip1_target_turns = hold_position0;
    log.hip2_target_turns = hold_position1;
  }
  log.hip1_current_a = hip1.current;
  log.hip2_current_a = hip2.current;
  log.hip1_current_target_a = hip1.current_target;
  log.hip2_current_target_a = hip2.current_target;
  log.hip1_supply_v = hip1.supply_voltage;
  log.hip2_supply_v = hip2.supply_voltage;
  log.hip1_supply_a = hip1.supply_current;
  log.hip2_supply_a = hip2.supply_current;
}

void hip_motor_log(LogSlow &log) {
  log.hip1_torque_nm = odrv0_user_data.torque;
  log.hip2_torque_nm = odrv1_user_data.torque;
  log.hip1_torque_target_nm = odrv0_user_data.torque_target;
  log.hip2_torque_target_nm = odrv1_user_data.torque_target;
  log.hip1_nm_per_a = odrv0_user_data.torque_per_amp;
  log.hip2_nm_per_a = odrv1_user_data.torque_per_amp;
  log.hip1_driver_temp_c = odrv0_user_data.driver_temperature;
  log.hip1_motor_temp_c = odrv0_user_data.motor_temperature;
  log.hip2_driver_temp_c = odrv1_user_data.driver_temperature;
  log.hip2_motor_temp_c = odrv1_user_data.motor_temperature;
  if (odrv0_user_data.received_heartbeat) {
    log.hip1_state = odrv0_user_data.last_heartbeat.Axis_State;
    log.hip1_error = odrv0_user_data.last_heartbeat.Axis_Error;
  }
  if (odrv1_user_data.received_heartbeat) {
    log.hip2_state = odrv1_user_data.last_heartbeat.Axis_State;
    log.hip2_error = odrv1_user_data.last_heartbeat.Axis_Error;
  }
  twai_status_info_t can;
  if (twai_get_status_info(&can) == ESP_OK) {
    log.can_missed = can.rx_missed_count;
    log.can_errors = can.bus_error_count;
  }
}
