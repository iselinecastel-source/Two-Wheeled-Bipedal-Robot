#pragma once
#include <SimpleFOC.h>
#include <SPI.h>

// AS5048A encoder over SPI, like MagneticSensorSPI of SimpleFOC, but it checks every reading.
// A reading damaged by electrical noise is replaced by the previous one and counted.
class WheelEncoder : public Sensor {
public:
  explicit WheelEncoder(int chip_select) : chip_select(chip_select) {}

  void init() override;
  float getSensorAngle() override;

  // Magnet strength: gain (0 to 255, high = weak field) and magnitude
  void read_magnet(uint16_t &gain, uint16_t &magnitude);

  bool lost() const { return consecutive_errors > 50; }   // no correct reading for about 10 ms
  uint32_t errors() const { return error_count; }

private:
  uint16_t exchange(uint16_t request);
  bool read(uint16_t request, uint16_t &value);

  const int chip_select;
  float angle = 0;                             // [rad]
  float refused_angle = 0;                     // of the previous reading, if jump_refused
  bool jump_refused = false;
  volatile uint32_t error_count = 0;
  volatile uint32_t consecutive_errors = 0;
};
