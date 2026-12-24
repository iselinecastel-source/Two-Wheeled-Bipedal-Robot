#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include "imu.h"

Adafruit_MPU6050 mpu;

#define SDA 48
#define SCL 21

float pitch_angle = 0;

uint32_t last_imu_time = 0;

float gyro_offset_y = 0;

void imu_init(bool verbose) {

  Wire.begin(SDA, SCL);
  Wire.setClock(400000);

  if (verbose) {
    Serial.println("Initializing IMU...");
  }

  while (!Serial) {
    delay(10); // will pause Zero, Leonardo, etc until serial console opens
  }

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_184_HZ);
  
  Serial.println("Calibrating gyro...");

  float sum = 0;

  for(int i = 0; i < 1000; i++)
  {
      sensors_event_t a,g,temp;
      mpu.getEvent(&a,&g,&temp);

      sum += g.gyro.y;

      delay(1);
  }

  Serial.println("Gyro calibration loop executed"); 

  gyro_offset_y = sum / 1000.0;

  Serial.print("Gyro offset:");
  Serial.println(gyro_offset_y);

  Serial.println("IMU ready");
  Serial.println("");

  if (verbose) {
    Serial.println("IMU initialized correctly");
    delay(5000);
  }

  delay(100);
}

IMUData imu_read() {

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);


  static uint32_t last_time = micros();

  uint32_t now = micros();

  float dt = (now-last_time)/1000000.0;

  last_time = now;



  // accelerometer angle
  float accel_pitch =
      atan2(a.acceleration.x,
            sqrt(
            a.acceleration.y*a.acceleration.y +
            a.acceleration.z*a.acceleration.z
            ))
            *180/M_PI;



  // gyro integration
  float gyro_rate =
      (g.gyro.y - gyro_offset_y)
      *180/M_PI;


  pitch_angle += gyro_rate * dt;



  // complementary filter

  pitch_angle =
      0.98* pitch_angle +
      0.02* accel_pitch;



  IMUData imu;

  imu.ax = a.acceleration.x;
  imu.ay = a.acceleration.y;
  imu.az = a.acceleration.z;


  imu.gx = g.gyro.x;
  imu.gy = g.gyro.y;
  imu.gz = g.gyro.z;


  imu.temp = temp.temperature;


  imu.pitch = pitch_angle;


  return imu;
}