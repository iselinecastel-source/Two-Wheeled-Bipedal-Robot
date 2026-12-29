// MPU6050 driver and pitch estimation with a complementary filter.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include "imu.h"
#include "logger.h"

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
static bool first_reading = true;

bool imu_init() {
  Wire.begin(SDA, SCL);
  Wire.setClock(400000);

  if (!mpu.begin()) {
    Serial.println("IMU: no answer");
    log_event("IMU: no answer");
    return false;
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_184_HZ);

  Serial.println("Calibrating gyro...");

  float sum = 0;
  for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum += g.gyro.y;
    delay(1);
  }
  gyro_offset_y = sum / GYRO_CALIBRATION_SAMPLES;

  Serial.printf("IMU ready, gyro offset %.4f rad/s\n", gyro_offset_y);
  first_reading = true;
  return true;
}

IMUData imu_read() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  static uint32_t last_time = 0;
  uint32_t now = micros();
  if (first_reading)
    last_time = now;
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

  // Start from the accelerometer, otherwise the filter needs a few seconds to reach the real angle
  if (first_reading) {
    pitch_angle = accel_pitch;
    first_reading = false;
  }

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
  imu.accel_pitch = accel_pitch;
  imu.pitch_rate = gyro_rate;

  return imu;
}
