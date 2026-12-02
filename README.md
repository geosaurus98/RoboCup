# RoboCup Autonomous Sorting Robot

![Platform](https://img.shields.io/badge/platform-Teensy%204.0-blue)
![Framework](https://img.shields.io/badge/framework-Arduino-green)
![PlatformIO](https://img.shields.io/badge/build-PlatformIO-orange)

An autonomous embedded robot designed and built for the University of Canterbury RoboCup competition. The robot navigates an arena, classifies objects by material (metal vs. non-metal), sorts them using a servo-driven mechanism, and deposits them at the correct coloured base — all without human input.

**1st place · University of Canterbury RoboCup Competition · Team project**

[Read the portfolio case study](https://george-johnson.vercel.app/projects/robocup)

<img src="docs/images/final-design.webp" alt="Clanker, the team's tracked autonomous RoboCup robot, on the lab bench" width="480">

---

## Table of Contents

- [Competition Footage](#competition-footage)
- [Overview](#overview)
- [Hardware](#hardware)
- [Software Architecture](#software-architecture)
- [State Machine Design](#state-machine-design)
- [Task Scheduling](#task-scheduling)
- [File Structure](#file-structure)
- [Setup](#setup)
- [Bluetooth Interface](#bluetooth-interface)
- [Authors](#authors)

---

## Competition Footage

<a href="https://www.youtube.com/playlist?list=PLJ0cnqiOyKyM"><img src="docs/images/video-thumbnail.webp" alt="Watch the RoboCup competition playlist" width="320"></a>

[Watch the full playlist on YouTube](https://www.youtube.com/playlist?list=PLJ0cnqiOyKyM)

<p>
  <a href="https://youtu.be/DAooKi4iVBo"><img src="https://i.ytimg.com/vi/DAooKi4iVBo/mqdefault.jpg" alt="Watch round 20" width="180"></a>
  <a href="https://youtu.be/fLRJatmzkzk"><img src="https://i.ytimg.com/vi/fLRJatmzkzk/mqdefault.jpg" alt="Watch round 40" width="180"></a>
  <a href="https://youtu.be/SVP1X-fpwyk"><img src="https://i.ytimg.com/vi/SVP1X-fpwyk/mqdefault.jpg" alt="Watch round 61" width="180"></a>
</p>

[Round 20](https://youtu.be/DAooKi4iVBo) · [Round 40](https://youtu.be/fLRJatmzkzk) · [Round 61](https://youtu.be/SVP1X-fpwyk)

<p>
  <a href="https://youtu.be/eTkOs81MGOg"><img src="https://i.ytimg.com/vi/eTkOs81MGOg/mqdefault.jpg" alt="Watch round 72" width="180"></a>
  <a href="https://youtu.be/M7_ww2779VY"><img src="https://i.ytimg.com/vi/M7_ww2779VY/mqdefault.jpg" alt="Watch round 77" width="180"></a>
  <a href="https://youtu.be/xzZgLHM4QYU"><img src="https://i.ytimg.com/vi/xzZgLHM4QYU/mqdefault.jpg" alt="Watch round 80" width="180"></a>
</p>

[Round 72](https://youtu.be/eTkOs81MGOg) · [Round 77](https://youtu.be/M7_ww2779VY) · [Round 80](https://youtu.be/xzZgLHM4QYU)

<p>
  <a href="https://youtu.be/pivgFha7fCQ"><img src="https://i.ytimg.com/vi/pivgFha7fCQ/mqdefault.jpg" alt="Watch round 81" width="180"></a>
</p>

[Round 81](https://youtu.be/pivgFha7fCQ)

---

## Overview

The robot operates as a closed-loop autonomous system. On startup it reads the colour sensor to identify its home base, then begins navigating the arena using a combination of TOF distance sensors, ultrasonic sensors, and an IMU. Objects are ingested by a spinning harvester and classified by an inductive proximity sensor — metal objects are deposited at the home base while non-metal objects are rejected. A PID controller manages heading correction and wall-following behaviour, and a three-layer FSM coordinates high-level decision making.

Key capabilities:

- Obstacle avoidance and corridor navigation using 9 distance sensors
- IMU-based heading control with PID correction
- Inductive metal detection for object classification
- Servo-controlled sorting arms and deposit gate
- Colour-based home/enemy base identification
- Timed return-to-base with priority logic
- IMU gravity-based stuck detection with Bluetooth-tunable thresholds
- Non-blocking cooperative multitasking via `TaskScheduler`

---

## Hardware

| Component | Part |
| --- | --- |
| Microcontroller | Teensy 4.0 |
| IMU | Adafruit BNO055 (heading, gravity, acceleration) |
| Object detection | VL53L1X TOF sensors ×4 (paired differential reading) |
| Wall detection | VL53L0X TOF sensors ×4 + 1 rear |
| Ultrasonic ranging | HC-SR04 ×4 (ISR-driven) |
| Colour sensing | TCS34725 (base identification) |
| IO expansion | SparkFun SX1509 (limit switches, XSHUT pins) |
| Display | SSD1306 128×64 OLED |
| Drive | Brushed DC motors via PWM ESCs |
| Sorting mechanism | 2× servo arms + 1× gate servo |
| Harvester | Brushed DC motor via ESC |
| Metal detection | Inductive proximity sensor |
| Wireless | Bluetooth UART (Serial7, 9600 baud) |
| Indicators | RGB LED + buzzer |

---

## Software Architecture

The codebase is divided into single-responsibility modules, each with its own `.cpp` / `.hpp` pair:

| Module | Role |
| --- | --- |
| `main` | Task scheduler setup, button handling, startup melody |
| `sensors` | Aggregates all sensor reads, filtering, and IMU smoothing |
| `movement` | Motor PWM output, harvester, servo arm and gate control |
| `controller` | PID error and turn direction calculation |
| `fsm` | Three-layer state machine (Goal / Detection / Drive) |
| `navigation` | IMU heading tracking and desired-heading management |
| `obstacleDetection` | Wall proximity, corridor detection, ramp detection |
| `weightDetection` | Object detection via paired TOF differential readings |
| `sorting` | Sorting FSM — detect, position, classify, deposit/drop, clear |
| `homing` | Colour-based base identification and return-to-base logic |
| `colour` | TCS34725 reading and colour classification |
| `ultrasound` | Non-blocking ISR-driven HC-SR04 measurement |
| `failSafe` | IMU-based stuck detection and reverse-count escape logic |
| `bluetooth` | Command parsing and live parameter tuning over UART |
| `debug` | Serial telemetry, OLED rendering, RGB LED state output |

---

## State Machine Design

The robot's behaviour is governed by three independent state machines that run every cycle:

![The detection state classifies sensor input, the goal state selects an objective, and the drive state selects how the robot moves](docs/images/fsm-diagram.webp)

On each scheduled update, the detection controller classifies the sensor inputs. The drive controller uses that detection state to choose a movement, such as reversing after a collision or turning towards a weight. The goal controller uses the detection state and other inputs, including the weight count and return-to-base timing, to choose between collecting a weight, following a heading, and avoiding a wall.

### Goal State

Controls the robot's current high-level objective:

| State | Behaviour |
| --- | --- |
| `pickupWeight` | Steer toward a detected object using TOF sensor error |
| `gotoHeading` | Navigate to a target compass heading via PID |
| `avoidWall` | Wall-follow and clear obstacles |

### Detection State

Tracks what the sensor array is currently observing:

| State | Trigger |
| --- | --- |
| `scanning` | Default — no significant detection |
| `weightDetectedFront` | Front TOF pair differential exceeds threshold |
| `weightDetectedSide` | Side TOF pair differential exceeds threshold |
| `wallClose` | Any distance sensor below minimum safe distance |
| `collision` | Front bumper switch triggered |
| `homeBase` | Colour sensor identifies home base colour |

### Drive State

Determines the physical movement command sent to the motors:

`Normal` · `Forward` · `Reverse` · `SlowReverse` · `Rotate` · `TurnLeft` · `TurnRight` · `Stop`

---

## Task Scheduling

All subsystems run as non-blocking tasks via the `TaskScheduler` library:

| Task | Interval | Purpose |
| --- | --- | --- |
| Sensors | 30 ms | Read and filter all sensor inputs |
| State machine | 25 ms | Update all three FSMs |
| Movement | 50 ms | Apply PID output to motors |
| Navigation | 50 ms | Update heading from IMU |
| Debug | 50 ms | Serial output and OLED refresh |
| Sorting | 150 ms | Run sorting FSM |
| Ultrasound | 1 ms | Trigger and read HC-SR04 sensors |
| Colour | 500 ms | Read base colour sensor |

---

## File Structure

```text
RoboCup/
├── docs/
│   └── images/                   # Robot photograph, FSM diagram and playlist thumbnail
├── src/
│   ├── main.cpp                  # Entry point, scheduler, button logic
│   ├── sensors.cpp / .hpp        # All sensor aggregation and filtering
│   ├── movement.cpp / .hpp       # Motor and servo control
│   ├── controller.cpp / .hpp     # PID controller
│   ├── fsm.cpp / .hpp            # Goal, detection, and drive state machines
│   ├── navigation.cpp / .hpp     # Heading tracking
│   ├── obstacleDetection.cpp     # Wall and obstacle logic
│   ├── weightDetection.cpp       # Object detection logic
│   ├── sorting.cpp / .hpp        # Sorting mechanism FSM
│   ├── homing.cpp / .hpp         # Base detection and return logic
│   ├── colour.cpp / .hpp         # Colour sensor
│   ├── ultrasound.cpp / .hpp     # Ultrasonic sensors
│   ├── failSafe.cpp / .hpp       # Stuck detection
│   ├── bluetooth.cpp / .hpp      # Wireless command interface
│   └── debug.cpp / .hpp          # Telemetry and display
├── include/                      # Shared headers
└── platformio.ini                # Build configuration
```

---

## Setup

**Requirements:** [PlatformIO](https://platformio.org/) with VS Code

1. Clone the repository:

   ```bash
   git clone https://github.com/geosaurus98/RoboCup.git
   cd RoboCup
   ```

2. Open the folder in VS Code with the PlatformIO extension installed.

3. All dependencies are fetched automatically from `platformio.ini`:

   | Library | Purpose |
   | --- | --- |
   | `TaskScheduler` | Cooperative task scheduling |
   | `VL53L0X` / `VL53L1X` | TOF distance sensing |
   | `Adafruit BNO055` | IMU (heading, gravity, accel) |
   | `Adafruit TCS34725` | Colour sensing |
   | `Adafruit SSD1306` + `GFX` | OLED display |
   | `FastLED` | RGB LED control |
   | `SparkFun SX1509` | IO expander |
   | `CircularBuffer` | Sensor value filtering |

4. Select the `teensy40` environment and click **Upload**.

---

## Bluetooth Interface

Connect to Serial7 at **9600 baud** to tune stuck-detection parameters at runtime:

| Command | Effect |
| --- | --- |
| `ADD XY` / `MINUS XY` | Increase / decrease XY gravity tolerance |
| `ADD Z` / `MINUS Z` | Increase / decrease Z gravity tolerance |
| `ADD QUIET` / `MINUS QUIET` | Increase / decrease quiet-cycles-needed threshold |

The robot responds with the updated parameter value after each command.

---

## Authors

**Josh Bergerson, George Johnson & Cole Stagg**  
Mechatronics Engineering — University of Canterbury
