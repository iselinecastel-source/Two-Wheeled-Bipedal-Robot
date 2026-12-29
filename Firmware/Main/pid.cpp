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

static BalanceTerms terms = {};

// The motors stay off until the START command (phone or serial)
bool running = false;

// Angle PID gains: the robot balances and recovers from a push with these
double Kp_angle = 6;
double Ki_angle = 16;
double Kd_angle = 0.2;

// Velocity PID gains
double Kp_velocity = 0.4;
double Ki_velocity = 0.15;
double Kd_velocity = 0;

// Max output of the angle loop [rad/s]. It must stay well above the driving speed: to slow down or
// to catch itself, the robot first has to go faster than that.
double angle_limit = 20;

// Speed at full stick [km/h]
double max_speed = 1.0;
const double MAX_SPEED_LIMIT = 1.7;   // half of angle_limit

double velocity_limit = 4;   // max output of the velocity loop: lean on each side of the balance angle [deg]

// Pitch at which the robot really balances [deg]. It is not exactly 0 and changes with the legs,
// so it is learned while the robot stands still: the lean that the velocity loop
// needs to stay in place moves slowly into it.
const double START_BALANCE_ANGLE = -1.5;
const double MAX_BALANCE_ANGLE = 10;
const double LEARNING_TIME = 5;           // [s]
const double LEARNING_TIME_HEIGHT = 2;    // faster while the height changes, and 3 s after [s]
static uint32_t last_height_change = 0;   // millis(), 0 = never
double balance_angle = START_BALANCE_ANGLE;

PID anglePID(
    &pitch,
    &angle_output,
    &desired_pitch,
    Kp_angle,
    Ki_angle,
    Kd_angle,
    DIRECT
);

// REVERSE: when the robot rolls one way, it must lean the other way to slow down
PID velocityPID(
    &measured_velocity,
    &desired_pitch,
    &desired_velocity,
    Kp_velocity,
    Ki_velocity,
    Kd_velocity,
    REVERSE
);

// Clears the memory of a PID. The library restarts from the last output, so it is set to 0 first.
static void reset_pid(PID &pid, double &output) {
  pid.SetMode(MANUAL);
  output = 0;
  pid.SetMode(AUTOMATIC);
}

// Keeps the memory of the PID, so a gain can change while the robot balances.
// Exception: when Ki goes to 0, nothing else would clear what the integral has accumulated.
static void set_gains(PID &pid, double &output, double Kp, double Ki, double Kd) {
  bool clear_integral = Ki == 0 && pid.GetKi() != 0;
  pid.SetTunings(Kp, Ki, Kd);
  if (clear_integral) reset_pid(pid, output);
}

static void apply_gains() {
  set_gains(anglePID, angle_output, Kp_angle, Ki_angle, 0);   // D is added in balance_update
  set_gains(velocityPID, desired_pitch, Kp_velocity, Ki_velocity, Kd_velocity);
}

void balance_init() {
  anglePID.SetMode(AUTOMATIC);
  anglePID.SetSampleTime(10);
  anglePID.SetOutputLimits(-angle_limit, angle_limit);

  velocityPID.SetMode(AUTOMATIC);
  velocityPID.SetSampleTime(100);
  velocityPID.SetOutputLimits(-velocity_limit, velocity_limit);

  apply_gains();

  Serial.println("[BALANCE READY]");
  Serial.println("Commands:");
  Serial.println("START, STOP");
  Serial.println("AP[value] angle Kp");
  Serial.println("AI[value] angle Ki");
  Serial.println("AD[value] angle Kd");
  Serial.println("VP[value] velocity Kp");
  Serial.println("VI[value] velocity Ki");
  Serial.println("VD[value] velocity Kd");
}

bool balance_command(String command) {
  command.trim();

  if (command == "STOP") {
    running = false;
    return true;
  }
  if (command == "START") {
    reset_pid(anglePID, angle_output);
    reset_pid(velocityPID, desired_pitch);
    running = true;
    return true;
  }

  if (command.length() < 3)
    return false;

  double *gain;
  if (command.startsWith("AP")) gain = &Kp_angle;
  else if (command.startsWith("AI")) gain = &Ki_angle;
  else if (command.startsWith("AD")) gain = &Kd_angle;
  else if (command.startsWith("VP")) gain = &Kp_velocity;
  else if (command.startsWith("VI")) gain = &Ki_velocity;
  else if (command.startsWith("VD")) gain = &Kd_velocity;
  else if (command.startsWith("KM")) gain = &max_speed;
  else return false;

  double value = command.substring(2).toFloat();

  // "+0.5" or "-0.5": relative change, rounded to 2 decimals
  if (command.charAt(2) == '+' || command.charAt(2) == '-')
    value = round((*gain + value) * 100) / 100;

  // The PID library refuses negative gains
  *gain = value > 0 ? value : 0;
  max_speed = min(max_speed, MAX_SPEED_LIMIT);

  apply_gains();
  return true;
}

BalanceGains balance_gains() {
  return {
    Kp_angle, Ki_angle, Kd_angle,
    Kp_velocity, Ki_velocity, Kd_velocity,
    max_speed, running
  };
}

bool balance_serial(const String &line) {
  if (!balance_command(line))
    return false;

  Serial.println(running ? "[PID UPDATE] running" : "[PID UPDATE] stopped, send START");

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

  return true;
}

void balance_forget_angle() {
  balance_angle = START_BALANCE_ANGLE;
}

bool balance_height_allowed(int direction) {
  if (direction == 0)
    return false;
  if (!running)
    return true;
  if (desired_velocity != 0)
    return false;   // driving: the lean is on purpose, so the balance angle cannot be learned
  last_height_change = millis();
  if (direction > 0 && fabs(balance_angle) > MAX_BALANCE_ANGLE - 2)
    return false;
  return fabs(desired_pitch) < 1.5 && fabs(measured_velocity) < 3;
}

BalanceTerms balance_terms() {
  return terms;
}

bool balance_active() {
  return running && (Kp_angle != 0 || Ki_angle != 0 || Kd_angle != 0);
}

float balance_update(
    float robot_pitch,
    float robot_pitch_rate,
    float wheel_velocity,
    float joystick_velocity
) {
  bool height_changed = last_height_change != 0 && millis() - last_height_change < 3000;
  bool standing_still = joystick_velocity == 0 && fabs(wheel_velocity) < (height_changed ? 3 : 1);
  if (running && standing_still)
    balance_angle += desired_pitch * 0.01 / (height_changed ? LEARNING_TIME_HEIGHT : LEARNING_TIME);   // called every 0.01 s
  balance_angle = constrain(balance_angle, -MAX_BALANCE_ANGLE, MAX_BALANCE_ANGLE);

  pitch = robot_pitch - balance_angle;
  measured_velocity = wheel_velocity;
  desired_velocity = joystick_velocity;

  // Called at 100 Hz. Each PID skips the calls that come before its own sample time.
  if (velocityPID.Compute()) {
    terms.speed_p = -Kp_velocity * (desired_velocity - measured_velocity);
    terms.speed_i = desired_pitch - terms.speed_p;   // includes D, which is normally 0
  }
  if (anglePID.Compute()) {
    terms.angle_p = Kp_angle * (desired_pitch - pitch);
    terms.angle_i = angle_output - terms.angle_p;
  }
  terms.balance_angle = balance_angle;
  terms.lean_target = balance_angle + desired_pitch;
  terms.angle_d = -Kd_angle * robot_pitch_rate;

  // D term from the gyro, which measures the pitch rate directly.
  // The library would calculate it from two pitch values, which amplifies the noise.
  double output = angle_output + terms.angle_d;
  return constrain(output, -angle_limit, angle_limit);
}
