# Two-Wheeled Bipedal Robot

Firmware for a self-balancing robot with two wheels and articulated legs, built around an ESP32-S3. The wheels are brushless motors driven with field-oriented control (FOC), and the robot is driven from a phone.

<!-- Add a photo or a GIF of the robot here -->

**Status: experimental prototype, work in progress.** The firmware runs the wheels, the IMU, the balance controller and the phone controller. The hip motors hold the legs, and the phone changes their height.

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

1. **Velocity loop (10 Hz):** compares the wheel speed with the joystick command and outputs a target pitch, limited to ±4° around the balance angle. To move forward, the robot has to lean forward. The balance angle is the pitch at which the robot really balances (about -1.5°, not exactly 0°). It changes with the height of the legs, so it is calibrated at 5 heights and interpolated between them. Where it is not calibrated yet, a correction is learned while the robot stands still.
2. **Angle loop (100 Hz):** compares the measured pitch with that target and outputs a wheel speed, limited to ±20 rad/s. This is twice the highest driving speed, because the robot has to go faster than its driving speed to slow down or catch itself.

SimpleFOC then holds that wheel speed. Its loop runs on every pass of `loop()`, because FOC needs to run as fast as possible.

The wheel control runs alone on core 1 of the ESP32, because it must never wait. The balance loops, the hip motors and the phone run on core 0.

The pitch comes from a complementary filter: 98% gyroscope, which is smooth but drifts, and 2% accelerometer, which is noisy but does not drift. The gyroscope offset is measured at startup.

## Hardware

| Part | Role |
|---|---|
| ESP32-S3 | Runs all the control code and the Wi-Fi access point |
| MPU6050 | Accelerometer and gyroscope, mounted flat with the chip facing up |
| 2 brushless motors, 11 pole pairs | Wheels |
| 2 three-phase PWM drivers | Wheel motor power |
| 2 AS5048 magnetic encoders | Wheel position and speed |
| 2 ODrive controllers | Hip motors, over CAN |
| CAN transceiver | Connects the ESP32-S3 to the CAN bus |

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
  hip_motor.*           Hip motors (ODrive over CAN): hold and move the legs
  encoder.*             Wheel encoders, with error detection
  logger.*              Sends the measurements to the computer
  black_box.*           Keeps the last measurements until a recording starts
  log_fields.h          Columns of the log files
  types.h               Shared data structures
Tests/                  One independent program per component
Tools/                  Recording script and graph page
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

1. Power the motors, then the ESP32 (5 V over USB). The wheels move slightly while the motors align. A computer is only needed to use the serial commands, at 115200 baud.
2. Keep the robot still while the gyroscope calibrates. The hips then lock the legs **where they are**, so put them in position first. `START` is refused if a part is not ready: fix it, then press **Reinit** on the phone to initialize everything again without restarting.

   **To place the legs by hand:** press `STOP`, **hold the robot**, then press **Reinit**. The legs become free. Move them, then press **Verrouiller**: they lock there and the robot initializes again. Lock them at their lowest position, because it becomes the 0 % height.
3. Hold the robot upright and send `START`. The motors are off until then, and `STOP` turns them off again. When the robot is lifted, the wheels stop by themselves: the hips no longer carry its weight, or its lean stays wrong for 0.5 s. They start again once it is back on the ground and upright. After 30 s in the air, it needs a new `START`. The angle gains already have working values. To change them:

   | Command | Sets |
   |---|---|
   | `AP`, `AI`, `AD` + value | Kp, Ki, Kd of the angle loop |
   | `VP`, `VI` + value | Kp, Ki of the velocity loop |
   | `HS` + value | Stiffness of the hips, from 1 (the PID saved in their motors) to 2 |
   | `KM` + value | Speed at full stick, 1.7 km/h at most |

   For example, `AP1.5` sets the angle Kp to 1.5. `AP+0.5` adds 0.5 to it. End each command with a new line.
4. Connect a phone to the robot's Wi-Fi and open `http://192.168.4.1`. The **START / STOP** button and the **Gains** section do the same as the serial commands. In landscape mode, the left stick moves the robot forward and backward, and the right stick turns it. Hold the **▲** or **▼** arrow to raise or lower the legs, with the left stick released. They stop when the arrow is released, and they wait whenever the robot needs time to find its new balance angle. The highest position, 100 %, is set from the **Zeros** section.

### Set the maximum height

Do this before the calibration, because it erases the calibrated angles. By hand, with the wheels stopped:

1. Lock the legs at their lowest position, **hold the robot**, then press **Reinit** to free them.
2. Extend both legs as far as they go, and press **Max ici** in the **Zeros** section. 100 % is set 2° before the shorter of the two, so that the motors never push against the end of travel.
3. Put the legs back at their lowest position and press **Verrouiller**.

The motors can also do it: with the legs locked and the robot held, ▲ in this section can go above 100 % (45° at most). Stop before anything touches, then press **Max ici**.

### Calibrate the balance angle

In the **Zeros** section of the phone page, with the robot balancing on its own:

1. Press **Aller** under a height and wait until the robot stands still.
2. Press **Calibrer le zero ici** and do not touch the robot: it averages its pitch for 4 s.
3. Repeat for the other heights, then press `STOP`. The angles are saved in the ESP32 at that moment, with the motors off.

The heights are measured from the position where the legs were locked, so always lock them at their lowest position. **HAN**, in the **Gains** section, makes the hips stiffer than the PID saved in their motors (1 = that PID, 2 = twice stiffer, the limit). Stiffer than that, the hip motors vibrate at about 60 Hz, mostly when the legs carry no weight. The gyroscope measures this vibration, and the balance loops pass it on to the wheels. The new gains are sent to the motors but not saved in them. These gains need the torque per amp of the motors, which is measured once while the legs carry the weight of the robot, then saved. Until then, the page shows `?` and the motors keep their own PID: hold the robot upright with its wheels on the ground and raise it a little with ▲.

### Gains for each height

By default, the **Gains** section applies to every height. In the **Zeros** section, the **Base** button of a height opens its own gains: change a value, and this height gets its own copy (the button shows **Perso**). Between two heights, the gains change progressively. **Gains de base** goes back to the common ones.

### What is saved

The gains, the maximum speed, the calibrated angles and the maximum height are kept when the robot is unplugged. They are saved **when the wheels are off**, about 1 s after `STOP`, because writing in the flash memory stops the wheel control for a moment.

## Record a test

The robot can send its measurements to a computer over USB. In the project folder:

```
./record legs_extended
```

Ctrl+C stops the recording. Each test gets its own folder in `logs/`, which Git ignores:

| File | Content |
|---|---|
| `report.html` | Graphs of the test, open it in a browser |
| `info.json` | Gains, code version, settings, lines lost |
| `fast.csv` | 100 lines per second: IMU, wheels, hips, each part of the controller, joystick |
| `slow.csv` | 1 line per second: temperatures, encoder magnets, loop speed, errors |
| `events.csv` | Commands, faults and messages of the robot |
| `can.csv` | Every CAN message, only with `--can` |
| `wheels.csv` | The wheels 1000 times per second, to study vibrations, only with `--wheels` |

**What happened before the recording is not lost.** From its startup, the robot keeps its events (why it started, what failed during the initialization, commands, faults), the last 24 s of movement at 20 lines per second, and one line per second of temperatures and errors. The next recording saves them in the subfolder `before/`, with their own `report.html`. After a failure, connect the USB cable **without restarting the robot**, then run `./record`: this memory is cleared when the ESP32 restarts, or once it is saved.

The recording can also be started before the robot is connected: it waits for it.

Add a column in `log_fields.h`. The wheel motor drivers measure neither the current nor the temperature. The script uses the Python installed by PlatformIO, and only one program can use the USB port at a time: close the serial monitor first.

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

- **Changes are saved after `STOP`, not while the robot balances.** If the power is cut before, they are lost.
- **`STOP` needs the phone or the serial connection.** If the phone disconnects, the joystick goes back to 0 after 0.5 s, but the robot keeps balancing.
- **The 1 A motor current limit has no effect** in SimpleFOC's voltage mode, which is the mode used here. Only the 6 V motor limit protects the motors from overheating.

## Roadmap

- [x] IMU, encoders and wheel motors
- [x] Cascaded PID controller with live tuning
- [x] Phone controller
- [x] CAN communication with the hip motors (test program)
- [ ] Validate and tune the balance on the robot
- [x] Start without a computer, with working gains
- [x] Release the joystick when the phone disconnects
- [x] Steering
- [x] Hip motors hold the legs while balancing
- [x] Change the height from the phone
- [ ] Wheel and leg coordination
- [ ] LQR controller, compared with the current PID

## Authors

**Iseline Castel** and **Kelsey Lomas**

The CAN code is based on the example from the [ODriveArduino](https://github.com/odriverobotics/ODriveArduino) library (MIT License, ODrive Robotics Inc.).
