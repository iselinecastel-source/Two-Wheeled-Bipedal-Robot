// Cascaded balance controller.
//
// Outer loop (10 Hz):  wheel velocity error -> desired pitch
// Inner loop (100 Hz): pitch error          -> wheel speed target

#include <Arduino.h>
#include <PID_v1.h>

#include "pid.h"
#include "settings.h"
#include "zero_angle.h"
#include "logger.h"

double desired_velocity = 0;
double measured_velocity = 0;

double desired_pitch = 0;   // from the P and I terms of the velocity loop
double lean_target = 0;     // the same with the D term, for the angle loop
double pitch = 0;

double angle_output = 0;

static BalanceTerms terms = {};

// The motors stay off until the START command (phone or serial)
bool running = false;

// Gains used now. They come from settings.cpp and depend on the height of the legs.
double Kp_angle = 0, Ki_angle = 0, Kd_angle = 0;
double Kp_velocity = 0, Ki_velocity = 0, Kd_velocity = 0;

// Max output of the angle loop [rad/s]. It must stay well above the driving speed: to slow down or
// to catch itself, the robot first has to go faster than that.
double angle_limit = 20;

double velocity_limit = 4;   // max output of the velocity loop: lean on each side of the balance angle [deg]

// Pitch at which the robot really balances [deg]. It is not exactly 0 and changes with the height of the
// legs. Where it is calibrated (zero_angle.cpp), only the stored value is used. Elsewhere, a correction is learned
// while the robot stands still: the lean that the velocity loop needs to stay in place moves slowly into it.
const double MAX_BALANCE_ANGLE = 10;
const double LEARNING_TIME = 5;           // [s]
const double LEARNING_TIME_HEIGHT = 2;    // faster while the height changes, and 3 s after [s]
static uint32_t last_height_change = 0;   // millis(), 0 = never
double learned_correction = 0;
double balance_angle = 0;
double leg_height = 0;   // [%], filtered

const double MAX_CORRECTION = 1.5;   // [deg]

// D term of the velocity loop: the wheel acceleration, filtered. Measured: when the lean target changes by 1 deg,
// the wheels first jump by about 2 rad/s to make the robot lean. With a faster filter (0.05 s), the D term
// reacts to its own jump, and in simulation the robot shakes.
const double ACCELERATION_FILTER = 0.2;    // [s]
static double filtered_velocity = 0;

// Calibration at the present height: average pitch while the robot stands still. If its speed is the same
// at the beginning and at the end, the robot did not accelerate on average, so this pitch is the balance angle.
const int ZERO_SAMPLES = 400;            // 4 s
static int zero_samples = -1;            // -1 = no calibration running
static double zero_sum = 0;

PID anglePID(
    &pitch,
    &angle_output,
    &lean_target,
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
    0,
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
static void set_gains(PID &pid, double &output, double Kp, double Ki) {
  if (Kp == pid.GetKp() && Ki == pid.GetKi())
    return;
  bool clear_integral = Ki == 0 && pid.GetKi() != 0;
  pid.SetTunings(Kp, Ki, 0);
  if (clear_integral) reset_pid(pid, output);
}

static void apply_gains() {
  Gains gains = settings_gains(leg_height);
  Kp_angle = gains.AP;
  Ki_angle = gains.AI;
  Kd_angle = gains.AD;
  Kp_velocity = gains.VP;
  Ki_velocity = gains.VI;
  Kd_velocity = gains.VD;
  set_gains(anglePID, angle_output, Kp_angle, Ki_angle);   // the D terms are added in balance_update
  set_gains(velocityPID, desired_pitch, Kp_velocity, Ki_velocity);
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
  Serial.println("AP, AI, AD + value: angle Kp, Ki, Kd");
  Serial.println("VP, VI, VD + value: velocity Kp, Ki, Kd");
  Serial.println("HS + value: hip stiffness, KM + value: speed at full stick");
}

bool balance_command(String command) {
  command.trim();

  if (command == "STOP") {
    running = false;
    return true;
  }
  if (command == "ZERO") {
    zero_samples = running && zero_angle_index(leg_height) >= 0 ? 0 : -1;
    zero_sum = 0;
    return true;
  }
  if (command == "START") {
    reset_pid(anglePID, angle_output);
    reset_pid(velocityPID, desired_pitch);
    running = true;
    return true;
  }

  return settings_command(command.c_str());
}

BalanceGains balance_gains() {
  return {
    Kp_angle, Ki_angle, Kd_angle,
    Kp_velocity, Ki_velocity, Kd_velocity,
    settings_max_speed(), running
  };
}

bool balance_serial(const String &line) {
  if (!balance_command(line))
    return false;
  apply_gains();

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
  learned_correction = 0;
}

bool balance_height_allowed(int direction) {
  if (direction == 0)
    return false;
  if (!running)
    return true;
  if (zero_angle_known(leg_height)) {
    last_height_change = millis();
    return true;    // the balance angle follows the height by itself
  }
  if (desired_velocity != 0)
    return false;   // driving: the lean is on purpose, so the balance angle cannot be learned
  last_height_change = millis();
  if (direction > 0 && fabs(balance_angle) > MAX_BALANCE_ANGLE - 2)
    return false;
  // Without a calibration, a high correction means that the balance angle did not follow yet
  return fabs(desired_pitch) < (zero_angle_calibrated() ? 3 : 1.5) && fabs(measured_velocity) < 3;
}

BalanceTerms balance_terms() {
  return terms;
}

bool balance_active() {
  return running && (Kp_angle != 0 || Ki_angle != 0 || Kd_angle != 0);
}

int balance_zero_progress() {
  return zero_samples < 0 ? -1 : 100 * zero_samples / ZERO_SAMPLES;
}

static void update_calibration(float robot_pitch, float wheel_velocity, float joystick_velocity) {
  if (zero_samples < 0)
    return;
  int index = zero_angle_index(leg_height);
  if (!running || index < 0) {
    zero_samples = -1;   // stopped, or the height changed
    return;
  }
  if (joystick_velocity != 0 || fabs(wheel_velocity) > 2) {
    zero_samples = 0;    // not still: start again
    zero_sum = 0;
    return;
  }
  zero_sum += robot_pitch;
  if (++zero_samples < ZERO_SAMPLES)
    return;

  zero_angle_set(index, zero_sum / ZERO_SAMPLES);
  learned_correction = balance_angle - zero_angle_at(leg_height);   // no jump: it then disappears slowly
  zero_samples = -1;
}

float balance_update(
    float robot_pitch,
    float robot_pitch_rate,
    float wheel_velocity,
    float joystick_velocity,
    float height
) {
  leg_height += 0.15 * (height - leg_height);   // 0.07 s
  apply_gains();

  bool height_changed = last_height_change != 0 && millis() - last_height_change < 3000;
  bool standing_still = joystick_velocity == 0 && fabs(wheel_velocity) < (height_changed ? 3 : 1);
  bool known = zero_angle_known(leg_height);
  if (known)
    learned_correction *= 0.98;   // disappears in about 1 s, without a jump
  else if (running && standing_still)
    learned_correction += desired_pitch * 0.01 / (height_changed ? LEARNING_TIME_HEIGHT : LEARNING_TIME);   // called every 0.01 s
  // Between calibrated heights, the correction only has to be small. A hand holding the robot must not teach it more.
  if (zero_angle_calibrated())
    learned_correction = constrain(learned_correction, -MAX_CORRECTION, MAX_CORRECTION);
  double calibrated = zero_angle_at(leg_height);
  balance_angle = constrain(calibrated + learned_correction, -MAX_BALANCE_ANGLE, MAX_BALANCE_ANGLE);
  learned_correction = balance_angle - calibrated;
  update_calibration(robot_pitch, wheel_velocity, joystick_velocity);

  pitch = robot_pitch - balance_angle;
  measured_velocity = wheel_velocity;
  desired_velocity = joystick_velocity;

  double acceleration = (wheel_velocity - filtered_velocity) / (ACCELERATION_FILTER + 0.01);   // [rad/s2]
  filtered_velocity += acceleration * 0.01;   // called every 0.01 s

  // Called at 100 Hz. Each PID skips the calls that come before its own sample time.
  if (velocityPID.Compute()) {
    terms.speed_p = -Kp_velocity * (desired_velocity - measured_velocity);
    terms.speed_i = desired_pitch - terms.speed_p;
  }
  // Same sign as P: the robot leans against its acceleration. The library would calculate D from two
  // speeds, without a filter.
  terms.speed_d = Kd_velocity * acceleration;
  lean_target = constrain(desired_pitch + terms.speed_d, -velocity_limit, velocity_limit);
  if (anglePID.Compute()) {
    terms.angle_p = Kp_angle * (lean_target - pitch);
    terms.angle_i = angle_output - terms.angle_p;
  }
  terms.balance_angle = balance_angle;
  terms.lean_target = balance_angle + lean_target;
  terms.angle_d = -Kd_angle * robot_pitch_rate;

  // D term from the gyro, which measures the pitch rate directly.
  // The library would calculate it from two pitch values, which amplifies the noise.
  double output = angle_output + terms.angle_d;
  return constrain(output, -angle_limit, angle_limit);
}
