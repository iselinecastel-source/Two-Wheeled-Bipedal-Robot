#pragma once
#include "types.h"

// Calibrates the gyro: the robot must stay still. Returns false if the sensor does not answer.
bool imu_init();

IMUData imu_read();
