# User guide

How to run the robot, calibrate it and record a test. To build and upload the firmware first, see the [README](../README.md#build-and-upload).

## Run it

> **Safety:** hold the robot on a stand with the wheels off the ground for the first run, and keep a way to cut the motor power. `SUPPLY_VOLTAGE` in `wheel_motor.cpp` and in the wheel tests must match the power supply: with a higher real voltage, the motors get more than the limits set in the code.

1. Power the motors with the 24 V DC supply, then the ESP32 (5 V over USB). The wheels move slightly while the motors align. A computer is only needed to use the serial commands, at 115200 baud.
2. Keep the robot still while the gyroscope calibrates, best on the ground. If it moves, the calibration starts again, up to 5 times, then the phone shows that the IMU is not ready. The hips then lock the legs **where they are**, so put them in position first. `START` is refused if a part is not ready: fix it, then press **Re-init** on the phone to initialize everything again without restarting.

   **To place the legs by hand:** press `STOP`, **hold the robot**, then press **Re-init**. The legs become free. Move them, then press **Lock**: they lock there and the robot initializes again. Lock them at their lowest position, because it becomes the 0 % height.
3. Hold the robot upright and send `START`. The motors are off until then, and `STOP` turns them off again. **Press `STOP` before you lift the robot:** in the air, the wheels keep trying to balance it and speed up. The angle gains already have working values. To change them:

   | Command | Sets |
   |---|---|
   | `AP`, `AI`, `AD` + value | Kp, Ki, Kd of the angle loop |
   | `VP`, `VI`, `VD` + value | Kp, Ki, Kd of the velocity loop |
   | `RP`, `RI`, `RD` + value | Kp, Ki, Kd of the side level |
   | `HS` + value | Stiffness of the hips, from 1 (the PID saved in their motors) to 2 |
   | `KM` + value | Speed at full stick, 1.7 km/h at most |
   | `LS` + value | Speed of the legs, 10 to 150 % of the height per second |

   For example, `AP1.5` sets the angle Kp to 1.5. `AP+0.5` adds 0.5 to it. End each command with a new line.
4. Connect a phone to the robot's Wi-Fi and open `http://192.168.4.1`. The **START / STOP** button and the **Gains** section do the same as the serial commands. In landscape mode, the left stick moves the robot forward and backward, and the right stick turns it. Tap the **▲** or **▼** arrow to move the legs by 1 %, or hold it to move them continuously. Their speed is **LEG**, behind **Side level** in the **Gains** section. The highest position, 100 %, is set from the **Zeros** section.

### Set the maximum height

Do this before the calibration, because it erases the calibrated angles. By hand, with the wheels stopped:

1. Lock the legs at their lowest position, **hold the robot**, then press **Re-init** to free them.
2. Extend both legs as far as they go, and press **Set max** in the **Zeros** section. 100 % is set 2° before the shorter of the two, so that the motors never push against the end of travel.
3. Put the legs back at their lowest position and press **Lock**.

The motors can also do it: with the legs locked and the robot held, ▲ in this section can go above 100 % (45° at most). Stop before anything touches, then press **Set max**.

### Calibrate the balance angle

In the **Zeros** section of the phone page, with the robot balancing on its own:

1. Press **Go** under a height and wait until the robot stands still.
2. Press **Set zero here** and do not touch the robot: it averages its pitch for 4 s.
3. Repeat for the other heights, then press `STOP`. The angles are saved in the ESP32 at that moment, with the motors off.

The heights are measured from the position where the legs were locked, so always lock them at their lowest position. **HIP**, in the **Gains** section, makes the hips stiffer than the PID saved in their motors (1 = that PID, 2 = twice stiffer, the limit). Stiffer than that, the hip motors vibrate at about 60 Hz, mostly when the legs carry no weight. The gyroscope measures this vibration, and the balance loops pass it on to the wheels. The new gains are sent to the motors but not saved in them. These gains need the torque per amp of the motors, which is measured once while the legs carry the weight of the robot, then saved. Until then, the page shows `?` and the motors keep their own PID: hold the robot upright with its wheels on the ground and raise it a little with ▲.

### Keep the body level from side to side

When one wheel is higher than the other, one leg gets longer and the other shorter, so that the body stays level.

1. Put the robot **on a flat floor**, raise the legs to 50 % and press **Set zero here**. The robot puts both legs at the same length, and also remembers the side tilt that it measures there. Until then, this function stays off.
2. The gains are behind **Side level**, in the **Gains** section. **RI** removes the tilt: higher is faster, but the robot can start to sway. **RD** slows the sway down. **RP** makes it react at once: it is the part of the ground's slope that the legs correct directly, from 0 to 1. It is 0 by default, because it is only tested in simulation: raise it step by step, up to about 0.8. All three at 0 turn the function off.

To make the robot lean by hand, use the **L2** and **R2** sliders: L2 makes the left leg shorter and R2 the right one, up to 10° of tilt.

It can use the whole travel of the legs: one at the top, the other at the bottom. Tilt the floor slowly, and don't pull a slope away from under the robot: with such different legs, it can fall sideways on a flat floor. The function is off when the wheels are off, and below 10 % of the height, where the legs rest on their stops. At the highest position, no leg can get longer, so the other one gets shorter and the robot goes down a little.

### Gains for each height

By default, the **Gains** section applies to every height. In the **Zeros** section, the **Base** button of a height opens its own gains: change a value, and this height gets its own copy (the button shows **Custom**). Between two heights, the gains change progressively. **Base gains** goes back to the common ones.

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
