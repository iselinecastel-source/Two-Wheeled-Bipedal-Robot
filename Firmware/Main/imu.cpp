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
#define GYRO_CALIBRATION_TRIES 5

// Complementary filter: the gyro is smooth but drifts, the accelerometer is noisy but does not drift.
// Weight of the accelerometer, 100 times per second:
// - wheels off: it corrects the angle in 0.5 s
// - balancing: 3.3 s. When the robot leans, it accelerates, and the accelerometer cannot tell the two apart.
//   Measured with 0.5 s: the angle was half of the real lean and out of step with it, so the robot kept
//   rocking for more than 6 s after a stop.
#define ACCEL_WEIGHT_OFF       0.02
#define ACCEL_WEIGHT_BALANCING 0.003
// In a turn, the centrifugal acceleration looks like a side tilt: the roll uses only the gyro
#define TURNING 0.3   // [rad/s]

Adafruit_MPU6050 mpu;

float pitch_angle = 0;     // [deg]
static float roll_angle = 0;                      // [deg]
static float gyro_offset_x = 0, gyro_offset_y = 0;   // [rad/s]
static bool first_reading = true;

// Average rate while the robot does not move. Returns false if it moved: the offset would be wrong,
// and the pitch would drift. Measured before a START: standard deviation 0.002 to 0.009 rad/s.
static bool calibrate_gyro() {
  const int HALF = GYRO_CALIBRATION_SAMPLES / 2;
  float sum[2] = {}, squares = 0, sum_x = 0;
  for (int i = 0; i < 2 * HALF; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    sum[i / HALF] += g.gyro.y;
    squares += g.gyro.y * g.gyro.y;
    sum_x += g.gyro.x;
    delay(1);
  }
  float mean = (sum[0] + sum[1]) / (2 * HALF);
  float deviation = sqrtf(fmaxf(0, squares / (2 * HALF) - mean * mean));
  if (deviation > 0.02f || fabsf(sum[0] - sum[1]) / HALF > 0.005f)   // [rad/s]
    return false;
  gyro_offset_y = mean;
  gyro_offset_x = sum_x / (2 * HALF);
  return true;
}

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

  for (int i = 0; i < GYRO_CALIBRATION_TRIES; i++) {
    if (calibrate_gyro()) {
      Serial.printf("IMU ready, gyro offset %.4f rad/s\n", gyro_offset_y);
      first_reading = true;
      return true;
    }
    log_event("IMU: the robot moved, gyro calibration again");
  }
  log_event("IMU: gyro not calibrated, keep the robot still");
  return false;
}

IMUData imu_read(bool balancing) {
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

  // Side tilt, the same way. Signs measured on the robot: both go up when leg 1 gets longer.
  float accel_roll =
      atan2(a.acceleration.y,
            sqrt(a.acceleration.x * a.acceleration.x +
                 a.acceleration.z * a.acceleration.z))
      * 180 / M_PI;
  float roll_rate = (g.gyro.x - gyro_offset_x) * 180 / M_PI;

  // Start from the accelerometer, otherwise the filter needs a few seconds to reach the real angle
  if (first_reading) {
    pitch_angle = accel_pitch;
    roll_angle = accel_roll;
    first_reading = false;
  }

  // Complementary filter
  pitch_angle += gyro_rate * dt;
  float weight = balancing ? ACCEL_WEIGHT_BALANCING : ACCEL_WEIGHT_OFF;
  pitch_angle += weight * (accel_pitch - pitch_angle);
  roll_angle += roll_rate * dt;
  if (!balancing || fabsf(g.gyro.z) < TURNING)
    roll_angle += weight * (accel_roll - roll_angle);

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
  imu.roll = roll_angle;
  imu.roll_rate = roll_rate;

  return imu;
}
