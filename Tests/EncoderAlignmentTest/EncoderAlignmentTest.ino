// Encoder alignment test: checks that each encoder reads the right angle all the way around.
//
// The motor turns the wheel slowly for one turn each way, without using the encoder (open loop).
// The program then compares the encoder with the angle the motor was given.
// A magnet that is off-center or tilted gives an error that repeats once or twice per turn.
//
// Keep the wheels off the ground. Open the Serial Monitor, then send 1 or 2 to test a wheel.
// Send anything during the test to stop it.

#include <SimpleFOC.h>
#include <SPI.h>

const int POLE_PAIRS = 11;
const float TEST_VOLTAGE = 3;       // [V]
const int POINTS = 88;              // measurements per turn
const int SUBSTEPS = 10;            // small steps between two measurements
const int CS_1 = 4;
const int CS_2 = 15;

// Voltage of the power supply [V]. It must match the real one BEFORE switching it on:
// at 24 V with 12 written here, the motors get twice the voltage set below.
const float SUPPLY_VOLTAGE = 24;

BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCMotor motor2 = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(37, 38, 39);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(46, 9, 10, 11);
MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, CS_1);
MagneticSensorSPI sensor2 = MagneticSensorSPI(AS5048_SPI, CS_2);

float forward[POINTS + 1];
float backward[POINTS + 1];

// Reads one 14-bit register of the AS5048A. The answer comes with the next transfer.
uint16_t readRegister(int cs, uint16_t command) {
  uint16_t value = 0;
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  for (int i = 0; i < 2; i++) {
    digitalWrite(cs, LOW);
    delayMicroseconds(1);
    value = SPI.transfer16(command);
    digitalWrite(cs, HIGH);
    delayMicroseconds(10);
  }
  SPI.endTransaction();
  return value & 0x3FFF;
}

// Moves the magnetic field by one measurement step. Returns false if the user stops the test.
bool moveField(BLDCMotor &m, Sensor &s, float &field, int direction) {
  for (int i = 0; i < SUBSTEPS; i++) {
    field += direction * _2PI / (POINTS * SUBSTEPS);   // wheel angle asked for [rad]
    m.setPhaseVoltage(TEST_VOLTAGE, 0, _normalizeAngle(field * POLE_PAIRS));
    s.update();
    delay(7);
  }
  return !Serial.available();
}

float readAngle(Sensor &s) {
  s.update();
  return s.getAngle();
}

bool turnWheel(BLDCMotor &m, Sensor &s) {
  const int RUNUP = POINTS / POLE_PAIRS;   // one electrical turn, to take up the friction
  float field = 0;

  for (int i = 0; i < RUNUP; i++) if (!moveField(m, s, field, 1)) return false;
  forward[0] = readAngle(s);
  for (int i = 1; i <= POINTS; i++) {
    if (!moveField(m, s, field, 1)) return false;
    forward[i] = readAngle(s);
  }
  for (int i = 0; i < RUNUP; i++) if (!moveField(m, s, field, 1)) return false;
  for (int i = 0; i < RUNUP; i++) if (!moveField(m, s, field, -1)) return false;
  backward[POINTS] = readAngle(s);
  for (int i = POINTS - 1; i >= 0; i--) {
    if (!moveField(m, s, field, -1)) return false;
    backward[i] = readAngle(s);
  }
  return true;
}

void report() {
  float turned = forward[POINTS] - forward[0];
  float sign = turned > 0 ? 1 : -1;
  Serial.printf("Encoder angle for one turn: %.1f deg (should be 360)\n", fabs(turned) * RAD_TO_DEG);
  if (fabs(fabs(turned) - _2PI) > 0.3f) {
    Serial.println("RESULT: the wheel did not follow the motor. Check that it turns freely.");
    return;
  }

  // Error at each point. The average of both directions cancels most of the friction.
  static float error[POINTS];
  float mean = 0, lag = 0;
  for (int i = 0; i < POINTS; i++) {
    error[i] = sign * (forward[i] + backward[i]) / 2 - _2PI * i / POINTS;
    mean += error[i] / POINTS;
    lag += fabs(forward[i] - backward[i]) / POINTS;
  }

  float s1 = 0, c1 = 0, s2 = 0, c2 = 0, worst = 0;
  Serial.println("Wheel [deg], encoder error [deg]");
  for (int i = 0; i < POINTS; i++) {
    float a = _2PI * i / POINTS;
    float e = (error[i] - mean) * RAD_TO_DEG;
    s1 += e * sin(a) * 2 / POINTS;
    c1 += e * cos(a) * 2 / POINTS;
    s2 += e * sin(2 * a) * 2 / POINTS;
    c2 += e * cos(2 * a) * 2 / POINTS;
    if (fabs(e) > worst) worst = fabs(e);
    if (i % 4 == 0) Serial.printf("%5.0f, %6.2f\n", a * RAD_TO_DEG, e);
  }

  Serial.printf("Error once per turn:  %.2f deg\n", sqrt(s1 * s1 + c1 * c1));
  Serial.printf("Error twice per turn: %.2f deg\n", sqrt(s2 * s2 + c2 * c2));
  Serial.printf("Difference between the two directions (friction): %.2f deg\n", lag * RAD_TO_DEG);
  Serial.printf("Worst error: %.2f deg on the wheel = %.0f deg for the motor\n", worst, worst * POLE_PAIRS);

  if (worst * POLE_PAIRS < 20) Serial.println("RESULT: GOOD");
  else if (worst * POLE_PAIRS < 45) Serial.println("RESULT: USABLE, but the motor loses some force");
  else Serial.println("RESULT: BAD, the encoder angle is wrong. Check the magnet.");
}

void testWheel(int number, BLDCMotor &m, MagneticSensorSPI &s, int cs) {
  Serial.printf("\n=== Wheel %d ===\n", number);

  uint16_t diagnostics = readRegister(cs, 0x7FFD);
  Serial.printf("Magnet: gain %u of 255, magnitude %u, %s\n",
                diagnostics & 0xFF, readRegister(cs, 0x7FFE),
                (diagnostics & 0x800) ? "field too WEAK" :
                (diagnostics & 0x400) ? "field too STRONG" : "field strength OK");

  Serial.println("Turning, about 17 seconds...");
  m.enable();
  bool finished = turnWheel(m, s);
  m.setPhaseVoltage(0, 0, 0);
  m.disable();

  if (finished) report();
  else Serial.println("Stopped.");
  while (Serial.available()) Serial.read();
  Serial.println("\nSend 1 or 2 to test a wheel.");
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  SPI.begin(6, 7, 5);
  sensor.init();
  sensor2.init();

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver2.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = 10;
  driver2.voltage_limit = 10;
  if (!driver.init() || !driver2.init()) {
    Serial.println("Driver init failed!");
    while (1) delay(10);
  }

  motor.linkDriver(&driver);
  motor2.linkDriver(&driver2);
  motor.init();
  motor2.init();
  motor.disable();
  motor2.disable();

  Serial.println("Send 1 or 2 to test a wheel.");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == '1') { delay(50); while (Serial.available()) Serial.read(); testWheel(1, motor, sensor, CS_1); }
    if (c == '2') { delay(50); while (Serial.available()) Serial.read(); testWheel(2, motor2, sensor2, CS_2); }
  }
}
