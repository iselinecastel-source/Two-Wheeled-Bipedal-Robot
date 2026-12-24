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

  Serial.print("A1:");
  Serial.print(sensor.getAngle());
  Serial.print('\t');

  Serial.print("V1:");
  Serial.print(sensor.getVelocity());
  Serial.print('\t');

  Serial.print("A2:");
  Serial.print(sensor2.getAngle());
  Serial.print('\t');

  Serial.print("V2:");
  Serial.println(sensor2.getVelocity());
}
