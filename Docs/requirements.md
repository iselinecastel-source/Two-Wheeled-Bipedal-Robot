# System requirements

The targets set before the design of the robot. They are **goals, not measured results**: the first working prototype does not meet all of them. For example, it does not jump.

## Project overview

**Project Goal:** Build a self balancing wheeled biped robot.
**Version:** 1.0
**Designed by:** Iseline CASTEL and Kelsey LOMAS
**Purpose:** To be a robot platform for learning about control systems.

## Requirements

### Functional requirements

| ID | Requirement | Type | Target | Priority |
| --- | --- | --- | --- | --- |
| F1 | Move forward and backwards | Response time | 10ms | High |
| F2 | Turn | One full turn | 1s | High |
| F3 | Stay upright | Controller stability | <1ms | High |
| F4 | Shift | Turning time delta | 2s | Medium |
| F5 | Jump | Jump height | 15cm | Low |
| F6 | Adjust height | Robot height | 30-50cm | High |
| F7 | Remote control | Range | 20m | High |

### Performance requirements

| ID | Function | Requirement |
| --- | --- | --- |
| P1 | F1 | The robot must be able to move forwards and backwards without tipping over, change direction, and respond quickly and with fluidity, ideally under 10ms. |
| P2 | F2 | The robot must be able to rotate on its axis, change rotation direction fluidly, and ideally complete a full turn in 1s without falling. |
| P3 | F3 | The robot must stay upright at all times and must not fall even with sudden changes in direction or velocity. It should also recover swiftly after disturbance. The controller response time should be <1ms. |
| P4 | F4 | The robot must be able to bend its right or left leg while keeping the other one upright in order to be able to lean into turns hopefully improving the turning time by 2 seconds compared to a turn without leaning. |
| P5 | F5 | The robot must be able to jump over small obstacles without falling or breaking any components, ideally up to 15cm off the ground. |
| P6 | F6 | The robot must be able to adjust its height dynamically even during movement going from 30cm to 50cm. |
| P7 | F7 | The robot must be remotely controllable up to 20m with line of sight. |

### Design constraints

| ID | Requirement | Reason |
| --- | --- | --- |
| DC1 | Use only and all parts from the Bill of Materials (BOM). | Coherence. |
| DC2 | Only M3 screws and their corresponding heat inserts must be used. | Manufacturing simplicity. |
| DC3 | Only PLA and TPU may be used | Coherence. |

### Architecture constraints

| ID | Requirement | Reason |
| --- | --- | --- |
| A1 | The robot's legs must be robust. | To allow it to jump without shattering. |
| A2 | The robot must have a lifting lug. | To prevent it from falling over during testing. |
| A3 | The robot must have TPU bumpers. | To protect against falls. |
| A4 | The robot should be easily assembled and disassembled. | Repair and manufacturing simplicity. |
| A5 | The center of mass (COM) should be in front of the robot and should not shift significantly upon height modification. | Balancing purposes. |
| A6 | The batteries and all other electronic components should be easily accessible for inspection (without the need to unscrew anything) inside a latched electronics compartment. | Repair simplicity. |
| A7 | The ESP32 port should be accessible without disassembling the robot or opening the electronics latch. | Programming simplicity. |
| A8 | All electronic components inside the robot's body should be able to withstand multiple shocks without coming apart. | Robustness. |
| A9 | Each robot leg link should be 15 cm long. | Balancing and motor torque purposes. |
| A10 | The robot naming convention should be as follows: \[TORSO, LEG_L, LEG_R, FOOT_L, FOOT_R, GLOBAL] | CAD simplicity. |
| A11 | All bottom parts (Tibia, Femur, Foot and structural mounting brackets) must be suitable for both 3D printing **and** CNC machining, the Body must be 3D printable. | For robustness and optionality. |
| A12 | The robot should be able to survive multiple falls without breaking. | Robustness. |
