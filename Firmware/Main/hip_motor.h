#pragma once

// Locks both hips where they are. Returns false if a motor does not answer or refuses to start.
bool hip_motor_init();

// Call it as often as possible
void hip_motor_move();

// False if a motor is not holding its position
bool hip_motor_holding();
