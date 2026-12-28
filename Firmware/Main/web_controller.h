#pragma once
#include "types.h"
#include "pid.h"

void web_controller_init(bool verbose = false);
void cleanup_clients();
void watchdog();
extern ControllerState controller;

// Gains section of the page
const int COMMAND_SIZE = 16;
bool web_controller_command(char *command);          // next command from the phone, false if none
bool web_controller_connected();                     // true once after a phone connects
void web_controller_send_status(const BalanceGains &gains, const RobotStatus &status);  // updates what the phone shows
