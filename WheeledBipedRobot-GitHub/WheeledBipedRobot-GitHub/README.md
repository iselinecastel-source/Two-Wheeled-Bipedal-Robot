# Two-Wheeled Bipedal Robot

Design and development of a self-balancing two-wheeled bipedal robot combining embedded systems, motor control, inertial sensing, and wireless communication.

The objective of this project is to develop a robotic platform capable of maintaining dynamic balance while moving on two wheels, with articulated legs intended to provide additional mobility and adaptability.

## Project Status

🚧 **Work in Progress — Experimental Prototype**

The current firmware includes wheel motor control, inertial measurements, PID-based balancing, and a wireless control interface. Hip motor integration and full-body stabilization are still under development.

## Features

- Field-Oriented Control (FOC) for brushless DC motors
- PID-based self-balancing algorithm
- Real-time orientation estimation using an IMU
- Magnetic rotary encoder feedback
- Wireless control through a web-based joystick
- CAN bus communication with ODrive motor controllers
- Real-time PID parameter tuning through serial communication
- Modular firmware architecture
- Independent hardware testing programs

## Hardware

| Component | Description |
|-----------|-------------|
| ESP32-S3 | Main microcontroller |
| MPU6050 | 6-axis accelerometer and gyroscope |
| BLDC Motors | Wheel actuation |
| AS5048 | Magnetic rotary encoders |
| ODrive | Hip motor controllers |
| CAN Bus | Communication with hip motor controllers |
| Wi-Fi | Wireless remote control |

## Software and Technologies

- C++
- Arduino IDE
- ESP32 Arduino Framework
- SimpleFOC
- PID Control
- CAN Bus / TWAI
- I2C and SPI Communication
- WebSocket Communication
- HTML, CSS and JavaScript

## Repository Structure

    .
    ├── Firmware/
    │   └── Main/
    │       ├── Main.ino
    │       ├── hip_motor.cpp
    │       ├── hip_motor.h
    │       ├── imu.cpp
    │       ├── imu.h
    │       ├── pid.cpp
    │       ├── pid.h
    │       ├── types.h
    │       ├── web_controller.cpp
    │       ├── web_controller.h
    │       ├── wheel_motor.cpp
    │       ├── wheel_motor.h
    │       └── wifi_config.h.example
    │
    ├── Tests/
    │   ├── AccelerometerTest/
    │   ├── CANMotorTest/
    │   ├── FOCMotorTest/
    │   ├── MagneticSensorTest/
    │   └── WifiControllerTest/
    │
    ├── .gitignore
    └── README.md

## Control Architecture

### 1. Inertial Measurement

The MPU6050 provides accelerometer and gyroscope measurements used to estimate the robot's pitch angle and monitor its orientation.

### 2. Balancing Control

A PID-based control algorithm processes the estimated pitch angle, wheel velocity, and user commands to calculate the target wheel velocity required for balance.

The balancing control loop runs at a nominal frequency of 100 Hz.

### 3. Motor Control

The wheel motors are controlled using the SimpleFOC library, with magnetic rotary encoders providing position and velocity feedback.

The FOC loop runs continuously to maintain motor responsiveness.

### 4. Wireless Communication

The ESP32-S3 hosts a wireless access point and a web-based control interface accessible from a smartphone.

Joystick commands are transmitted through WebSocket communication.

### 5. Hip Motor Control

Communication with the ODrive motor controllers is implemented through the ESP32-S3 TWAI interface.

Integration of the hip motors into the main balancing control loop is still in progress.

## Pin Configuration

| Function | GPIO |
|----------|------|
| IMU SDA | 48 |
| IMU SCL | 21 |
| SPI SCK | 6 |
| SPI MISO | 7 |
| SPI MOSI | 5 |
| Encoder 1 CS | 4 |
| Encoder 2 CS | 15 |
| Motor 1 PWM | 37, 38, 39 |
| Motor 2 PWM | 46, 9, 10 |
| Motor 2 Enable | 11 |
| CAN TX | 43 |
| CAN RX | 44 |

## Installation

### Required Libraries

The following library versions were used in the original development environment.

| Library | Version |
|---------|---------|
| ESP32 Arduino Core | 3.3.8 |
| SimpleFOC | 2.4.0 |
| PID | 1.2.0 |
| ODriveArduino | 0.10.9 |
| Adafruit MPU6050 | 2.2.9 |
| Adafruit Unified Sensor | 1.1.15 |
| Adafruit BusIO | 1.17.4 |
| ArduinoJson | 7.4.3 |
| Async TCP | 3.4.10 |
| ESP Async WebServer | 3.11.2 |

### Setup Instructions

1. Clone or download this repository.
2. Install Arduino IDE.
3. Install the ESP32 board support package.
4. Install the required libraries.
5. Select the ESP32S3 Dev Module board.
6. Enable USB CDC On Boot.
7. Configure the Wi-Fi credentials.
8. Open `Firmware/Main/Main.ino`.
9. Compile the firmware.

### Wi-Fi Configuration

Copy `wifi_config.h.example` to `wifi_config.h`.

Configure your own access point name and password, then remove the placeholder `static_assert` line.

Repeat this procedure in the `WifiControllerTest` directory when testing the wireless controller.

The Wi-Fi configuration files are excluded from version control through `.gitignore`.

## Hardware Testing

Independent test programs are provided to validate individual hardware components before full system integration.

| Test | Purpose |
|------|---------|
| AccelerometerTest | IMU initialization and sensor measurements |
| CANMotorTest | CAN communication and ODrive motor control |
| FOCMotorTest | Brushless motor control using SimpleFOC |
| MagneticSensorTest | Magnetic encoder feedback |
| WifiControllerTest | Wireless communication and joystick interface |

## Development Roadmap

- [x] ESP32-S3 firmware architecture
- [x] IMU data acquisition
- [x] Magnetic encoder integration
- [x] BLDC motor control using SimpleFOC
- [x] Wireless joystick interface
- [x] PID balancing algorithm implementation
- [x] CAN communication implementation
- [ ] Experimental validation of dynamic balance
- [ ] PID tuning and performance optimization
- [ ] Hip motor integration
- [ ] Coordinated wheel and leg control
- [ ] Communication loss protection
- [ ] Full-body stabilization
- [ ] Mechanical and electrical documentation

## Safety

This project is an experimental robotic prototype.

The current firmware does not yet include fully validated communication-loss protection or emergency motor shutdown.

Motor testing should be performed with appropriate mechanical support, current limitations, and an independent emergency stop mechanism.

## Future Improvements

- Advanced state estimation and sensor fusion
- Model-based control techniques
- Linear Quadratic Regulator (LQR) implementation
- Adaptive leg height control
- Improved dynamic stability
- Autonomous navigation
- Real-time telemetry and data logging

## References

- [SimpleFOC Documentation](https://docs.simplefoc.com/)
- [ODrive Documentation](https://docs.odriverobotics.com/)
- [ESP32 Arduino Documentation](https://docs.espressif.com/projects/arduino-esp32/en/latest/)
- [Arduino Documentation](https://docs.arduino.cc/)

The CAN communication implementation incorporates elements from the ODrive Arduino CAN examples.

## Author

- **Iseline Castel**
- **Kelsey Lomas**

Robotics | Embedded Systems | Automatic Control | Mechatronics
