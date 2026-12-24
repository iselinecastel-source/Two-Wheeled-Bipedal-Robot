#pragma once
#include "types.h"


void web_controller_init(bool verbose = false);
void cleanup_clients();
void watchdog();
extern ControllerState controller;