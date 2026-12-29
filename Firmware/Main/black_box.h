#pragma once
#include <Arduino.h>
#include "log_fields.h"

// Keeps the last measurements in memory when no computer is recording, from the startup of the robot.
// logger.cpp sends them when a recording starts. They are lost if the ESP32 restarts.
//
// Nothing is kept while the robot does nothing, so a failure stays in memory until it is recorded.

void black_box_init();
void black_box_event(const char *text);

// Call it every 10 ms. True when the measurements must be given: 20 times per second while the robot
// is moving, and for 5 s after each event.
bool black_box_wanted(bool moving);
void black_box_fast(const LogFast &values);
void black_box_slow(const LogSlow &values);

// Gives every message to send, and clears the memory if all of them could be sent
enum BlackBoxMessage : uint8_t { BEFORE_FAST = 7, BEFORE_SLOW = 8, BEFORE_EVENT = 9, BEFORE_END = 10 };
void black_box_send(bool (*send)(uint8_t type, const void *data, uint16_t length));
