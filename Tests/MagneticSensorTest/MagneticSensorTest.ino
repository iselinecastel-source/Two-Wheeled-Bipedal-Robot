#include <SimpleFOC.h>

// MagneticSensorSPI(MagneticSensorSPIConfig_s config, int cs)
//  config  - SPI config
//  cs      - SPI chip select pin 
// magnetic sensor instance - SPI
MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, 4);
MagneticSensorSPI sensor2 = MagneticSensorSPI(AS5048_SPI, 15);
// alternative constructor (chipselsect, bit_resolution, angle_read_register, )
// MagneticSensorSPI sensor = MagneticSensorSPI(10, 14, 0x3FFF);

void setup() {
  // monitoring port
  Serial.begin(115200);
  SPI.begin(6,7,5);

  // initialise magnetic sensor hardware
  sensor.init();
  sensor2.init();
  // Same setting as the main firmware: less noise on the speed
  sensor.min_elapsed_time = 0.001;
  sensor2.min_elapsed_time = 0.001;
  Serial.println("Sensors ready");
  _delay(1000);
}

void loop() {
  // iterative function updating the sensor internal variables
  // it is usually called in motor.loopFOC()
  // this function reads the sensor hardware and 
  // has to be called before getAngle nad getVelocity

  sensor.update();
  sensor2.update();

  // Print in fixed-width columns, 10 times per second.
  // The sensors are still read on every loop, so no turn is missed.
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.printf("A1:%8.2f, V1:%7.2f, A2:%8.2f, V2:%7.2f\n",
                  sensor.getAngle(), sensor.getVelocity(),
                  sensor2.getAngle(), sensor2.getVelocity());
  }
}
