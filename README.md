# Autonomous Sorting Robot

An embedded robotics system designed to autonomously navigate, detect objects, and sort them based on colour and weight. Built using Arduino-compatible hardware with a modular architecture and task-based scheduling.

---

## Features

- Autonomous navigation with obstacle avoidance
- Colour detection and classification
- Weight-based sorting mechanism
- Finite State Machine (FSM) for behaviour control
- Task scheduling using cooperative multitasking
- Homing capability (return-to-base)
- Ultrasound-based distance sensing
- Bluetooth communication
- Fail-safe detection
- Button-controlled start/stop with debounce logic
- Startup buzzer melody

---

## System Architecture

The system is divided into modular components, each responsible for a specific subsystem:

- **Movement** – Motor control and driving logic
- **Sensors** – General sensor handling
- **Ultrasound** – Distance measurement
- **Obstacle Detection** – Real-time obstacle identification
- **Navigation** – Path planning and obstacle avoidance
- **Sorting** – Object handling and classification
- **Colour** – Colour detection
- **Weight Detection** – Load cell reading and classification
- **FSM** – High-level decision making
- **Controller** – Behaviour coordination
- **Homing** – Return-to-base logic
- **Bluetooth** – Wireless communication
- **Fail-Safe** – Error and safety handling
- **Debug** – Serial and LED debugging tools

The system runs using a task scheduler to simulate parallel execution.

---

## Task Scheduling

The robot uses the `TaskScheduler` library to run tasks at fixed intervals:

| Task          | Interval (ms) |
|---------------|---------------|
| Sensors       | 30            |
| Movement      | 50            |
| Debug         | 50            |
| State Machine | 25            |
| Ultrasound    | 1             |
| Navigation    | 50            |
| Sorting       | 150           |
| Colour        | 500           |

This allows responsive, non-blocking behaviour across all subsystems.

---

## Control Logic

The robot starts and stops using a physical button:

- Press and hold (>300 ms) → Toggle start/stop
- Debounce protection prevents false triggers
- LED indicates robot state

````cpp
// Example from main.cpp
if (buttonHeld > 300) {
    robotRunning = !robotRunning;
}
````

---

## Finite State Machine (FSM)

The FSM controls the robot's behaviour, including:

- Searching for objects
- Navigating the environment
- Detecting and classifying objects
- Sorting objects by colour and weight
- Returning to base

This ensures structured and predictable operation.

---

## Hardware Overview

Typical components used:

- Microcontroller (Arduino / Teensy)
- DC motors + motor driver
- Ultrasonic sensor (e.g. HC-SR04)
- Colour sensor
- Load cell / weight sensor
- Servo / actuator for sorting
- Push button + LED indicator
- Buzzer
- Bluetooth module

---

## File Structure

````
├── main.cpp
├── bluetooth.cpp / .hpp
├── colour.cpp / .hpp
├── controller.cpp / .hpp
├── debug.cpp / .hpp
├── failSafe.cpp / .hpp
├── fsm.cpp / .hpp
├── homing.cpp / .hpp
├── movement.cpp / .hpp
├── navigation.cpp / .hpp
├── obstacleDetection.cpp / .hpp
├── sensors.cpp / .hpp
├── sorting.cpp / .hpp
├── ultrasound.cpp / .hpp
└── weightDetection.cpp / .hpp
````

---

## Setup & Installation

1. Clone the repository:
````bash
   git clone <your-repo-url>
````
2. Open the project in Arduino IDE or PlatformIO
3. Install required libraries:
   - `TaskScheduler`
4. Upload to your microcontroller

---

## Usage

1. Power the robot
2. Press and hold the button to start
3. The robot will:
   - Navigate the environment
   - Detect objects
   - Sort based on colour and weight
4. Hold the button again to stop

---

## Authors

**Josh Bergerson & George Johnson & Cole Stagg**  
University of Canterbury
