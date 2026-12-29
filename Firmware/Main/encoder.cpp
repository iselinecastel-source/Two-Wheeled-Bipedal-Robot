// AS5048A magnetic encoder over SPI, with error detection.

#include "encoder.h"

// Read requests: address, read bit (14) and parity bit (15)
const uint16_t READ_ANGLE = 0xFFFF;
const uint16_t READ_MAGNITUDE = 0x7FFE;
const uint16_t READ_GAIN = 0x7FFD;
const uint16_t CLEAR_ERROR = 0x4001;

const float MAX_JUMP = 0.2;   // more than this between two readings is an error [rad]

static bool far(float a, float b) {
  float distance = fabsf(a - b);
  return min(distance, _2PI - distance) > MAX_JUMP;
}

void WheelEncoder::init() {
  pinMode(chip_select, OUTPUT);
  digitalWrite(chip_select, HIGH);
  consecutive_errors = 0;
  Sensor::init();
}

uint16_t WheelEncoder::exchange(uint16_t request) {
  digitalWrite(chip_select, LOW);
  uint16_t answer = SPI.transfer16(request);
  digitalWrite(chip_select, HIGH);
  return answer;
}

// The encoder answers a request during the next exchange
bool WheelEncoder::read(uint16_t request, uint16_t &value) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  exchange(request);
  delayMicroseconds(50);   // same pause as MagneticSensorSPI
  uint16_t answer = exchange(0);

  // Bit 15: even parity. Bit 14: the encoder received a wrong request (or is not connected).
  bool parity_ok = __builtin_parity(answer) == 0;
  bool error_flag = answer & 0x4000;
  if (error_flag) {
    delayMicroseconds(1);
    exchange(CLEAR_ERROR);
    delayMicroseconds(1);
    exchange(0);
  }
  SPI.endTransaction();

  value = answer & 0x3FFF;
  return parity_ok && !error_flag;
}

float WheelEncoder::getSensorAngle() {
  uint16_t raw;
  bool ok = read(READ_ANGLE, raw);
  float new_angle = raw * _2PI / 16384;

  // An impossible jump is refused, unless it confirms the reading refused just before
  bool jump = ok && far(new_angle, angle);
  if (jump)
    ok = jump_refused && !far(new_angle, refused_angle);
  jump_refused = jump && !ok;
  refused_angle = new_angle;

  if (ok) {
    angle = new_angle;
    consecutive_errors = 0;
  } else {
    error_count = error_count + 1;
    consecutive_errors = consecutive_errors + 1;
  }
  return angle;
}

void WheelEncoder::read_magnet(uint16_t &gain, uint16_t &magnitude) {
  uint16_t value;
  if (read(READ_GAIN, value))
    gain = value & 0xFF;
  if (read(READ_MAGNITUDE, value))
    magnitude = value;
}
