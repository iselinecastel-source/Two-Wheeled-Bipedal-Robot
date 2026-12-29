#pragma once
#include "types.h"

// Calibrates the gyro: the robot must stay still. Returns false if it moved, or if the sensor does not answer.
bool imu_init();

// balancing: the wheels are on. Call it 100 times per second.
IMUData imu_read(bool balancing);
