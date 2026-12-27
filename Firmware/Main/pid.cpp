// Cascaded balance controller.
//
// Outer loop (10 Hz):  wheel velocity error -> desired pitch
// Inner loop (100 Hz): pitch error          -> wheel speed target

#include <Arduino.h>
#include <PID_v1.h>

#include "pid.h"

double desired_velocity = 0;
double measured_velocity = 0;

double desired_pitch = 0;
double pitch = 0;

double angle_output = 0;

// All gains start at 0, so the wheels stay still until the gains
// are sent over serial (see balance_serial).

// Angle PID gains
double Kp_angle = 0;
double Ki_angle = 0;
double Kd_angle = 0;

// Velocity PID gains
double Kp_velocity = 0;
double Ki_velocity = 0;
double Kd_velocity = 0;

double angle_limit = 10;     // max output of the angle loop [rad/s]
double velocity_limit = 2;   // max output of the velocity loop [deg]

PID anglePID(
    &pitch,
    &angle_output,
    &desired_pitch,
    Kp_angle,
    Ki_angle,
    Kd_angle,
    DIRECT
);

PID velocityPID(
    &measured_velocity,
    &desired_pitch,
    &desired_velocity,
    Kp_velocity,
    Ki_velocity,
    Kd_velocity,
    DIRECT
);

void balance_init() {
  anglePID.SetTunings(Kp_angle, Ki_angle, Kd_angle);
  velocityPID.SetTunings(Kp_velocity, Ki_velocity, Kd_velocity);

  anglePID.SetMode(AUTOMATIC);
  anglePID.SetSampleTime(10);
  anglePID.SetOutputLimits(-angle_limit, angle_limit);

  velocityPID.SetMode(AUTOMATIC);
  velocityPID.SetSampleTime(100);
  velocityPID.SetOutputLimits(-velocity_limit, velocity_limit);

  Serial.println("[BALANCE READY]");
  Serial.println("Commands:");
  Serial.println("AP[value] angle Kp");
  Serial.println("AI[value] angle Ki");
  Serial.println("AD[value] angle Kd");
  Serial.println("VP[value] velocity Kp");
  Serial.println("VI[value] velocity Ki");
  Serial.println("VD[value] velocity Kd");
}

void balance_serial() {
  if (!Serial.available())
    return;

  String command = Serial.readStringUntil('\n');
  command.trim();

  if (command.length() < 3)
    return;

  char loopType = command.charAt(0);   // A = angle, V = velocity
  char gainType = command.charAt(1);   // P, I or D
  float value = command.substring(2).toFloat();

  if (loopType == 'A') {
    if (gainType == 'P')
      Kp_angle = value;
    else if (gainType == 'I')
      Ki_angle = value;
    else if (gainType == 'D')
      Kd_angle = value;

    anglePID.SetTunings(Kp_angle, Ki_angle, Kd_angle);
  }
  else if (loopType == 'V') {
    if (gainType == 'P')
      Kp_velocity = value;
    else if (gainType == 'I')
      Ki_velocity = value;
    else if (gainType == 'D')
      Kd_velocity = value;

    velocityPID.SetTunings(Kp_velocity, Ki_velocity, Kd_velocity);
  }

  // Reset the PID states after a gain change
  anglePID.SetMode(MANUAL);
  velocityPID.SetMode(MANUAL);

  // The PID library restarts from the last output: without this, the wheels keep their old speed
  angle_output = 0;
  desired_pitch = 0;

  anglePID.SetMode(AUTOMATIC);
  velocityPID.SetMode(AUTOMATIC);

  Serial.println("[PID UPDATE]");

  Serial.print("Angle PID: ");
  Serial.print(Kp_angle);
  Serial.print(" ");
  Serial.print(Ki_angle);
  Serial.print(" ");
  Serial.println(Kd_angle);

  Serial.print("Velocity PID: ");
  Serial.print(Kp_velocity);
  Serial.print(" ");
  Serial.print(Ki_velocity);
  Serial.print(" ");
  Serial.println(Kd_velocity);
}

bool balance_active() {
  return Kp_angle != 0 || Ki_angle != 0 || Kd_angle != 0;
}

float balance_update(
    float robot_pitch,
    float wheel_velocity,
    float joystick_velocity
) {
  pitch = robot_pitch;
  measured_velocity = wheel_velocity;
  desired_velocity = joystick_velocity;

  // Called at 100 Hz. Each PID skips the calls that come before its own sample time.
  velocityPID.Compute();
  anglePID.Compute();

  return angle_output;
}
