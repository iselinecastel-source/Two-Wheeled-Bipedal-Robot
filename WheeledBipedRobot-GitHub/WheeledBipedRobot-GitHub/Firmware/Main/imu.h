#pragma once
#include "types.h"

void imu_init(bool verbose = false);
IMUData imu_read();
