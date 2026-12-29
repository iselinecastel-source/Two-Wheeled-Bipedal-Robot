// Data logger: binary messages over USB, turned into CSV files by Tools/record.py.
//
// Message: 0xA5 0x5A, type (1 byte), length (2), data, checksum (2, CRC-16/CCITT of type to data).
// Every data starts with the time in microseconds (4 bytes), except INFO.

#include <Arduino.h>
#include <freertos/ringbuf.h>

#include "logger.h"
#include "black_box.h"

enum MessageType : uint8_t { FAST = 1, SLOW = 2, CAN = 3, EVENT = 4, INFO = 5, WHEELS = 6 };

const uint32_t BUFFER_SIZE = 24 * 1024;      // about 1 s
const uint32_t KEEP_ALIVE_TIMEOUT = 5000;    // [ms]
const uint16_t MAX_DATA = 3000;

static RingbufHandle_t buffer = nullptr;
static volatile bool active = false;
static volatile bool can_wanted = false;
static volatile bool wheels_wanted = false;
static volatile bool black_box_to_send = false;
static bool info_wanted = false;
static uint32_t last_keep_alive = 0;
static volatile uint32_t lost_lines = 0;

static uint16_t crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length--) {
    crc ^= *data++ << 8;
    for (int i = 0; i < 8; i++)
      crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

// Writes a whole message, and returns its length
static uint16_t build(uint8_t *message, uint8_t type, const uint32_t *time, const void *data, uint16_t length) {
  uint16_t total = length + (time ? 4 : 0);
  message[0] = 0xA5;
  message[1] = 0x5A;
  message[2] = type;
  message[3] = total & 0xFF;
  message[4] = total >> 8;
  uint8_t *p = message + 5;
  if (time) {
    memcpy(p, time, 4);
    p += 4;
  }
  memcpy(p, data, length);
  uint16_t crc = crc16(message + 2, total + 3);
  memcpy(p + length, &crc, 2);
  return total + 7;
}

static void add(MessageType type, const void *data, uint16_t length, bool with_time = true) {
  if (!active || !buffer)
    return;

  uint16_t total = length + (with_time ? 4 : 0);
  void *item;
  if (total > MAX_DATA || xRingbufferSendAcquire(buffer, &item, total + 7, 0) != pdTRUE) {
    lost_lines = lost_lines + 1;
    return;
  }

  uint32_t now = micros();
  build(static_cast<uint8_t *>(item), type, with_time ? &now : nullptr, data, length);
  xRingbufferSendComplete(buffer, item);
}

// Only writes when there is enough room, so a computer that stops reading never blocks the robot.
// Returns false if the recording stopped.
static bool write(const uint8_t *message, size_t length) {
  while (active && Serial.availableForWrite() < (int)length)
    delay(1);
  if (active)
    Serial.write(message, length);
  return active;
}

static bool send_before(uint8_t type, const void *data, uint16_t length) {
  static uint8_t message[300];
  if (length + 7 > (int)sizeof(message))
    return true;
  return write(message, build(message, type, nullptr, data, length));
}

static void send_task(void *) {
  while (true) {
    size_t length;
    uint8_t *message = static_cast<uint8_t *>(xRingbufferReceive(buffer, &length, portMAX_DELAY));
    if (!message)
      continue;
    if (black_box_to_send) {
      black_box_to_send = false;
      black_box_send(send_before);
    }
    write(message, length);
    vRingbufferReturnItem(buffer, message);
  }
}

void logger_init() {
  buffer = xRingbufferCreate(BUFFER_SIZE, RINGBUF_TYPE_NOSPLIT);
  black_box_init();
  xTaskCreatePinnedToCore(send_task, "logger", 4096, nullptr, 1, nullptr, 0);
}

bool logger_command(const String &line) {
  if (!line.startsWith("LOG"))
    return false;

  if (line == "LOGSTOP") {
    active = false;
  } else if (line == "LOGINFO") {
    info_wanted = true;
  } else {
    if (!active) {
      lost_lines = 0;
      info_wanted = true;
      black_box_to_send = true;
    }
    can_wanted = line.indexOf("CAN") > 0;
    wheels_wanted = line.indexOf("WHEELS") > 0;
    active = true;
  }
  last_keep_alive = millis();
  return true;
}

bool logger_info_wanted() {
  bool wanted = info_wanted && active;
  info_wanted = false;
  return wanted;
}

bool logger_active() {
  if (active && millis() - last_keep_alive > KEEP_ALIVE_TIMEOUT)
    active = false;
  return active;
}

uint32_t logger_lost_lines() {
  return lost_lines;
}

void log_info(const String &json) {
  add(INFO, json.c_str(), json.length(), false);
}

void log_event(const char *text) {
  if (active)
    add(EVENT, text, strlen(text));
  else
    black_box_event(text);
}

void log_fast(const LogFast &values) {
  add(FAST, &values, sizeof(values));
}

void log_slow(const LogSlow &values) {
  add(SLOW, &values, sizeof(values));
}

void log_wheels(const LogWheels &values) {
  if (wheels_wanted)
    add(WHEELS, &values, sizeof(values));
}

void log_can(bool sent, uint32_t id, bool request, uint8_t length, const uint8_t *data) {
  if (!can_wanted)
    return;
  uint8_t message[12] = {(uint8_t)(sent | request << 1), (uint8_t)id, (uint8_t)(id >> 8), length};
  if (data)
    memcpy(message + 4, data, min<int>(length, 8));
  add(CAN, message, sizeof(message));
}
