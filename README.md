# Two-Wheeled Bipedal Robot

A self-balancing robot with two wheels and articulated legs, designed and built by two engineering students: mechanics, electronics and firmware. It stands on its two wheels, drives, turns and changes its height, controlled from a phone.

![The robot turns and drives forward, controlled from the phone](Media/driving.gif)

> ## First working prototype, no batteries
>
> This version runs on an **external 24 V DC power supply**, connected with cables that are visible in the videos. It does **not** run on batteries yet. Batteries are the next step.

| Changes its height while balancing (2x speed) | Recovers after a push from the front and back | Recovers after a push from the side |
|:---:|:---:|:---:|
| ![Height change](Media/height_change.gif) | ![Push from the front and back](Media/push.gif) | ![Push from the side](Media/push_side.gif) |

| Keeps its body level when the ground tilts | Balances again after being lifted (older version) | And sometimes, it wobbles and falls |
|:---:|:---:|:---:|
| ![One leg folds while a tray lifts one wheel, and the body stays level](Media/side_level.gif) | ![Lift](Media/lift.gif) | ![Wobble and fall](Media/fall.gif) |

**Full videos (no sound):** [balancing](Media/videos/balancing.mp4) · [driving and turning](Media/videos/driving_and_turning.mp4) · [driving forward](Media/videos/driving_forward.mp4) · [height change](Media/videos/height_change.mp4) · [push, front and back](Media/videos/push_front_and_back.mp4) · [push, from the side](Media/videos/push_side.mp4) · [body level on a tilted tray](Media/videos/side_level.mp4) · [lift and put back](Media/videos/lift_and_put_back.mp4) · [a failure: wobble and fall](Media/videos/wobble_and_fall.mp4)

## What works

- **Balance** on two wheels, standing still, driving and turning
- **Height change** from the phone while balancing, with a balance angle calibrated at 5 heights
- **Recovery** after a push
- **Level body** when the ground tilts sideways slowly: one leg gets shorter and the other longer
- **Phone controller** over the robot's own Wi-Fi: joysticks, live tuning and calibration, with no app to install
- **Measurements**: 100 lines per second to a computer, with a page of graphs for each test, and a memory of what happened before a failure

| | |
|---|---|
| Mass | 2.14 kg |
| Wheel diameter | 9.5 cm |
| Maximum driving speed | 1 km/h by default, 1.7 km/h at most |
| Cost of the parts | [433 €](Docs/BOM.md) before shipping |
| Power | External 24 V DC supply |

## How it works

```mermaid
flowchart LR
    Phone["Phone joystick"] -->|target wheel speed| V["Velocity PID<br/>10 Hz"]
    V -->|target pitch| A["Angle PID<br/>100 Hz"]
    A -->|wheel speed target| F["SimpleFOC<br/>velocity control"]
    F --> M["2 wheel motors"]
    IMU["MPU6050 +<br/>complementary filter"] -->|pitch| A
    M -->|wheel speed| V
```

Two PID controllers are cascaded:

1. **Velocity loop (10 Hz):** compares the wheel speed with the joystick command and outputs a target pitch, limited to ±4° around the balance angle. To move forward, the robot has to lean forward. The balance angle is the pitch at which the robot really balances (about -1.5°, not exactly 0°). It changes with the height of the legs, so it is calibrated at 5 heights and interpolated between them. Its D term makes the robot lean against its own acceleration, which damps the back and forth after a stop.
2. **Angle loop (100 Hz):** compares the measured pitch with that target and outputs a wheel speed, limited to ±20 rad/s. This is twice the highest driving speed, because the robot has to go faster than its driving speed to slow down or catch itself.

A separate loop keeps the body level from side to side (100 Hz), by making one leg longer and the other shorter. The side tilt of the body, minus the tilt made by the legs, gives the slope of the ground. The P term corrects this slope directly, the I term removes the tilt that is left, and the D term slows the sway down.

SimpleFOC then holds that wheel speed. Its loop runs on every pass of `loop()`, because FOC needs to run as fast as possible.

The wheel control runs alone on core 1 of the ESP32, because it must never wait. The balance loops, the hip motors and the phone run on core 0.

The pitch comes from a complementary filter: mostly the gyroscope, which is smooth but drifts, slowly corrected by the accelerometer, which is noisy but does not drift. The correction takes about 3 s while the robot balances. It has to be slow, because a robot that leans also accelerates, and the accelerometer cannot tell the two apart: with a correction in 0.5 s, the measured lean was half of the real one, and the robot kept rocking after each stop. The gyroscope offset is measured at startup, and measured again if the robot moved.

### Gains

The default gains, found by testing on the robot. They can be changed from the phone while it balances.

> **These values are not up to date.** The robot was tuned again from the phone after this table was written, and the phone keeps its gains in the robot, not in this repository.

| Loop | Kp | Ki | Kd | Output |
|---|---|---|---|---|
| Velocity, 10 Hz | 0.4 | 0.02 | 0.03 | Target pitch, ±4° |
| Angle, 100 Hz | 4.5 | 16 | 0.2 | Wheel speed, ±20 rad/s |

The hips use the position controller built into their motors, made 1.5 times stiffer by the firmware. The gains can also be different for each height.

More settings were added to the phone page since then:

| On the phone | What it changes |
|---|---|
| **RP**, **RI**, **RD** | Gains of the side level |
| **HIP** | Stiffness of the hips |
| **LEG** | Speed of the legs when the height changes |
| **MAX** | Driving speed at full stick |
| **L2** and **R2** sliders | Lean to the left or to the right, up to 10° |

The [user guide](Docs/user_guide.md) explains how to use them.

## Hardware

| Part | Role |
|---|---|
| ESP32-S3-DevKitC-1 N8R8 | Runs all the control code and the Wi-Fi access point |
| MPU6050 | Accelerometer and gyroscope, mounted flat with the chip facing up |
| 2 iPower GM3506 brushless motors, 11 pole pairs | Wheels |
| 2 SimpleFOC Mini drivers | Wheel motor power |
| 2 AS5048A magnetic encoders, 14 bits | Wheel position and speed |
| 2 SteadyWin GIM6010-8 geared motors, with a built-in ODrive-compatible controller | Hips, over CAN |
| SN65HVD230 CAN transceiver | Connects the ESP32-S3 to the CAN bus |
| External 24 V DC power supply | Powers the motors |

The legs and the body were designed in Onshape. They are 3D printed in PLA, and the tires in TPU. The wheel comes from an existing model found online. The seller, price and mass of each part are in the [bill of materials](Docs/BOM.md).

| ![Side view](Media/photos/side.jpg) | ![Three-quarter view](Media/photos/three_quarter.jpg) | ![Back view](Media/photos/back.jpg) |
|:---:|:---:|:---:|
| Side | Three-quarter | Back |

### Wiring

```mermaid
flowchart LR
    ESP["ESP32-S3"]
    ESP -->|"I2C: SDA 48, SCL 21"| IMU["MPU6050"]
    ESP -->|"SPI: SCK 6, MISO 7, MOSI 5<br/>CS 4"| E1["Encoder 1"]
    ESP -->|"same SPI bus<br/>CS 15"| E2["Encoder 2"]
    ESP -->|"PWM 37, 38, 39"| D1["Driver 1"] --> M1["Wheel motor 1"]
    ESP -->|"PWM 46, 9, 10<br/>enable 11"| D2["Driver 2"] --> M2["Wheel motor 2"]
    ESP -->|"TX 43, RX 44"| T["CAN transceiver"]
    T -->|"500 kbit/s, node 1"| O1["ODrive 1"]
    T -->|"node 2"| O2["ODrive 2"]
```

## Documentation

| Document | Content |
|---|---|
| [User guide](Docs/user_guide.md) | Run the robot, calibrate it, record a test |
| [Project report (PDF)](Docs/report/report.pdf) | Design choices, electronics, mechanics, 3D printing and the problems found. Translated from French, it describes the robot in June 2026, before it could balance |
| [Bill of materials](Docs/BOM.md) | Parts, sellers, prices and mass |
| [Requirements](Docs/requirements.md) | Targets set before the design |

## Repository structure

```
Firmware/Main/          Main firmware
  Main.ino              Setup and main loop
  imu.*                 MPU6050 and pitch estimation
  pid.*                 Balance controller and serial tuning
  wheel_motor.*         Wheel motors (SimpleFOC)
  web_controller.*      Wi-Fi access point and phone controller
  settings.*            Gains for each height, kept without power
  zero_angle.*          Calibrated balance angle for each height
  level.*               Keeps the body level from side to side
  hip_motor.*           Hip motors (ODrive over CAN): hold and move the legs
  encoder.*             Wheel encoders, with error detection
  logger.*              Sends the measurements to the computer
  black_box.*           Keeps the last measurements until a recording starts
  log_fields.h          Columns of the log files
  types.h               Shared data structures
Tests/                  One independent program per component
Tools/                  Recording script and graph page
Docs/                   User guide, report, bill of materials, requirements
Media/                  Videos and photos
record                  Starts a recording
platformio.ini          PlatformIO settings
select_sketch.py        Lets PlatformIO build the test programs
```

## Build and upload

First, copy `Firmware/Main/wifi_config.h.example` to `wifi_config.h` in the same folder. Set a password of 8 to 63 characters and delete the `static_assert` line. Git ignores this file, so the password stays private.

### With PlatformIO (VS Code)

1. Install the PlatformIO IDE extension and open this folder.
2. Choose the program in the bottom bar: `Default` is the main firmware, and each test has its own name.
3. Click **Upload**. It compiles first, and `platformio.ini` sets the board and installs the libraries.

### With the Arduino IDE

1. Install the ESP32 board package and the libraries below.
2. Select **ESP32S3 Dev Module**, with **USB CDC On Boot: Enabled**, **Flash Size: 4MB** and **PSRAM: Disabled**.
3. Open `Firmware/Main/Main.ino` and upload it.

### Versions

| Library | Version |
|---|---|
| ESP32 Arduino Core | 3.3.8 (Arduino IDE), 3.3.12 (PlatformIO) |
| Simple FOC | 2.4.0 |
| PID | 1.2.0 |
| ODriveArduino | 0.10.9 |
| Adafruit MPU6050 | 2.2.9 |
| Adafruit Unified Sensor | 1.1.15 |
| Adafruit BusIO | 1.17.4 |
| ArduinoJson | 7.4.3 |
| Async TCP | 3.4.10 |
| ESP Async WebServer | 3.11.2 |

## Run it

> **Safety:** hold the robot on a stand with the wheels off the ground for the first run, and keep a way to cut the motor power. `SUPPLY_VOLTAGE` in `wheel_motor.cpp` and in the wheel tests must match the power supply: with a higher real voltage, the motors get more than the limits set in the code.

1. Power the motors with the 24 V DC supply, then the ESP32 (5 V over USB).
2. Keep the robot still while the gyroscope calibrates.
3. Connect a phone to the robot's Wi-Fi and open `http://192.168.4.1`.
4. Hold the robot upright and press **START**.

The first use needs two more steps, setting the maximum height and calibrating the balance angle. They are in the [user guide](Docs/user_guide.md).

## Tests

Run these one at a time before the full firmware, to check each part on its own.

| Program | PlatformIO name | Checks |
|---|---|---|
| `AccelerometerTest` | `test_accelerometer` | MPU6050 readings |
| `MagneticSensorTest` | `test_encoders` | Angle and speed of both encoders |
| `EncoderAlignmentTest` | `test_encoder_alignment` | Encoder accuracy over one turn, to check that the magnet is centered |
| `FOCMotorTest` | `test_wheel_motors` | Both wheel motors with SimpleFOC |
| `CANMotorTest` | `test_hip_motors` | Both ODrive controllers: connects and holds position |
| `WifiControllerTest` | `test_phone_controller` | Phone controller (in the Arduino IDE, it needs its own `wifi_config.h`) |

## Known limitations

- **No batteries.** The robot needs its external 24 V DC power supply.
- **It wobbles from side to side when the height changes a lot or fast**, because the legs stick, then move one after the other. It can fall, as in the last GIF above.
- **The loop that keeps the body level is too slow** when the slope of the ground changes quickly, so the robot can tip over.
- **It sometimes drifts slowly**, mostly after a fall or after being lifted.
- **The hip motors vibrate at about 60 Hz** when they are made more than twice as stiff as their own settings, so the firmware limits the stiffness.
- **Changes are saved after `STOP`, not while the robot balances.** If the power is cut before, they are lost.
- **It does not know when it is lifted.** The wheels speed up in the air, so press `STOP` first. An earlier version stopped them by itself, but it also stopped them on obstacles.
- **`STOP` needs the phone or the serial connection.** If the phone disconnects, the joystick goes back to 0 after 0.5 s, but the robot keeps balancing.
- **The 1 A motor current limit has no effect** in SimpleFOC's voltage mode, which is the mode used here. Only the 7 V limit protects the wheel motors, with an estimate of their heat that lowers it. The motors are small: from a standstill, the robot can only climb obstacles of a few millimetres.

## Roadmap

- [x] Balance, drive and turn
- [x] Change the height while balancing
- [ ] Run on batteries
- [x] Keep the body level from side to side, by moving each leg on its own
- [ ] Make this correction faster
- [ ] Stand up alone from its rest position
- [ ] LQR controller, compared with the current PID

## Authors

**Iseline Castel** and **Kelsey Lomas**

The mechanical design started as a course project at UTBM (Belfort, France) in spring 2026.

The CAN code is based on the example from the [ODriveArduino](https://github.com/odriverobotics/ODriveArduino) library (MIT License, ODrive Robotics Inc.).
