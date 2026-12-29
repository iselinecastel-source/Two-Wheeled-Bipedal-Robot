#pragma once
#include <Arduino.h>
#include "log_fields.h"

// Sends measurements to Tools/record.py over USB, starting with what black_box.cpp kept before the recording.
//
// The log_...() functions copy the data in a buffer and return at once: if the buffer is full, the
// line is lost and counted. A low priority task sends the buffer.

void logger_init();

// Commands of record.py: LOG (every second, otherwise the logging stops), LOGINFO, LOGSTOP.
// "LOG CAN WHEELS" also sends the CAN messages and the 1000 Hz wheel measurements.
bool logger_command(const String &line);

// True once when the computer needs the description of the test: answer with log_info()
bool logger_info_wanted();

bool logger_active();
uint32_t logger_lost_lines();

void log_info(const String &json);
void log_event(const char *text);
void log_fast(const LogFast &values);
void log_slow(const LogSlow &values);
void log_wheels(const LogWheels &values);
void log_can(bool sent, uint32_t id, bool request, uint8_t length, const uint8_t *data);
