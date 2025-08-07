#ifndef BLUETOOTH_H
#define BLUETOOTH_H

// ====== Include Dependencies ======
#include <Servo.h>           // Servo control (required for actuators)
#include "sorting.hpp"       // Custom sorting logic
#include "movement.hpp"      // Robot movement logic
#include "sensors.hpp"       // Sensor management and readings

// ====== Bluetooth Serial Configuration ======
#define BT Serial7
// ============================================

// Enum to represent Bluetooth commands
enum class BTCommand {
  ADD,
  MINUS,
  UNKNOWN
};

// Converts a string to a BTCommand enum
BTCommand parseCommand(const String& cmd);

// ====== Function Declarations ======
// Initializes the Bluetooth module
void bluetooth_setup();

// Handles incoming and outgoing Bluetooth communication
void bluetooth_task();

// Parses and responds to commands received via Bluetooth
void processCommand(const String& cmd);

// ====== External Sensor Instance ======
// Reference to global sensor management object
extern Sensors sensors;




#endif  // BLUETOOTH_H
