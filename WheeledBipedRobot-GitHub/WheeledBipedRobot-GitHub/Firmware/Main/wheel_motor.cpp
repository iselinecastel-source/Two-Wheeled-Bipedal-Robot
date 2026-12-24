#include <Arduino.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include "wheel_motor.h"

// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(11);
BLDCMotor motor2 = BLDCMotor(11);

BLDCDriver3PWM driver = BLDCDriver3PWM(37, 38, 39);
BLDCDriver3PWM driver2 = BLDCDriver3PWM(46, 9, 10,11);

MagneticSensorSPI sensor = MagneticSensorSPI(AS5048_SPI, 4);
MagneticSensorSPI sensor2 = MagneticSensorSPI(AS5048_SPI, 15);

// instantiate the commander
//Commander command = Commander(Serial);
//void doMotor(char* cmd) { command.motor(&motor, cmd); }
//void doMotor2(char* cmd) { command.motor(&motor2, cmd); }

void wheel_motor_init() { 
  // enable more verbose output for debugging
  // comment out if not needed
  //SimpleFOCDebug::enable(&Serial);
  SPI.begin(6,7,5);


  sensor.init();
  sensor2.init();

  //Serial.println("Sensor ready");
  sensor.min_elapsed_time = 0.001;
  sensor2.min_elapsed_time = 0.001;

  // link the motor to the sensor
  motor.linkSensor(&sensor);
  motor2.linkSensor(&sensor2);

  // driver config
  // power supply voltage [V]
  driver.voltage_limit = 12;
  driver2.voltage_limit = 12;
  // driver init
  if(!driver.init()){
    Serial.println("Driver init failed for motor 1!");
    return;
  }
  
  if(!driver2.init()){
    Serial.println("Driver init failed for motor 2!");
    return;
  }

  // link driver
  motor.linkDriver(&driver);
  motor2.linkDriver(&driver2);

  // aligning voltage
  motor.voltage_sensor_align = 3;
  motor2.voltage_sensor_align = 3;
  motor.current_limit = 1;
  motor2.current_limit = 1;
  // set motion control loop to be used
  
  motor.controller = MotionControlType::velocity;

  motor2.controller = MotionControlType::velocity;
  // comment out if not needed
  //motor.useMonitoring(Serial);
  //motor2.useMonitoring(Serial);

  // initialize motor
  if(!motor.init()){
    Serial.println("Motor init failed for motor 1!");
    return;
  }
  // align sensor and start FOC
  if(!motor.initFOC()){
    Serial.println("FOC init failed for motor 1!");
    return;
  }

  // initialize motor
  if(!motor2.init()){
    Serial.println("Motor init failed for motor 2!");
    return;
  }
  // align sensor and start FOC
  if(!motor2.initFOC()){
    Serial.println("FOC init failed for motor 2!");
    return;
  }

  // set the initial motor target
  //motor.target = 2; // Volts 
  // angle PID controller
  //motor.P_angle.P = 10; // default P=20

  // set the initial motor target
  //motor2.target = 2; // Volts 
  // angle PID controller
  //motor2.P_angle.P = 10; // default P=20

  // add target command M
  //command.add('M', doMotor, "Motor 1");
  //command.add('N', doMotor2, "Motor 2");

  //Serial.println(F("Motor ready."));
  //Serial.println(F("Set the target using serial terminal and command M:"));
  _delay(1000);
}

void wheel_motor_move() {
  // main FOC algorithm function
  motor.loopFOC();

  // Motion control function
  motor.move();

  // main FOC algorithm function
  motor2.loopFOC();

  // Motion control function
  motor2.move();

  // user communication
  //command.run();
}

void wheel_motor_setSpeed(float leftSpeed, float rightSpeed) {
    motor.target = leftSpeed;
    motor2.target = rightSpeed;
}

float speed = 0;
float wheel_speed(){
  speed = (motor.shaftVelocity() + motor2.shaftVelocity()) / 2.0;
  return speed;
}