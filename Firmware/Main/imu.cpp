// MPU6050 driver and pitch estimation with a complementary filter.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include "imu.h"

#define SDA 48
#define SCL 21

#define GYRO_CALIBRATION_SAMPLES 1000

// Complementary filter weights: the gyro is smooth but drifts,
// the accelerometer is noisy but does not drift.
#define GYRO_WEIGHT  0.98
#define ACCEL_WEIGHT 0.02

Adafruit_MPU6050 mpu;

float pitch_angle = 0;     // [deg]
float gyro_offset_y = 0;   // [rad/s]

void imu_init(bool verbose) {
  Wire.begin(SDA, SCL);
  Wire.setClock(400000);

  if (verbose) {
    Serial.println("Initializing IMU...");
  }

  // Gives a computer 3 s to open the serial port, then starts without it
  uint32_t start = millis();
  while (!Serial && millis() - start < 3000) {
    delay(10);
  }

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) delay(10);
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_184_HZ);

  // The robot must stay still during the calibration
  Serial.println("Calibrating gyro...");

  float sum = 0;
  for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.y;
    delay(1);
  }

  Serial.println("Gyro calibration loop executed");

  gyro_offset_y = sum / (double)GYRO_CALIBRATION_SAMPLES;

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
  float dt = (now - last_time) / 1000000.0;   // [s]
  last_time = now;

  // Pitch from the accelerometer [deg]
  float accel_pitch =
      atan2(a.acceleration.x,
            sqrt(a.acceleration.y * a.acceleration.y +
                 a.acceleration.z * a.acceleration.z))
      * 180 / M_PI;

  // Pitch rate from the gyro [deg/s]
  // Minus sign: with the chip facing up, a positive rotation around Y makes acceleration.x go down
  float gyro_rate = -(g.gyro.y - gyro_offset_y) * 180 / M_PI;

  // Complementary filter
  pitch_angle += gyro_rate * dt;
  pitch_angle = GYRO_WEIGHT * pitch_angle + ACCEL_WEIGHT * accel_pitch;

  IMUData imu;

  imu.ax = a.acceleration.x;
  imu.ay = a.acceleration.y;
  imu.az = a.acceleration.z;

  imu.gx = g.gyro.x;
  imu.gy = g.gyro.y;
  imu.gz = g.gyro.z;

  imu.temp = temp.temperature;
  imu.pitch = pitch_angle;
  imu.pitch_rate = gyro_rate;

  return imu;
}
