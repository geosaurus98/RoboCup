#include "bluetooth.hpp"

// ====== Global Variables ======
String command = "";                  // Stores incoming Bluetooth command
static unsigned long lastSend = 0;    // Timestamp for throttling outgoing data

// ====== Setup Function ======
void bluetooth_setup() {
  BT.begin(9600);                     // Initialize Bluetooth
  Serial.println("System Initialized. Bluetooth ready.");
}

// ====== Bluetooth Task Loop ======
void bluetooth_task() {
  // ---- Handle Incoming Bluetooth Data ----
  while (BT.available()) {
    char c = BT.read();
    Serial.write(c);                  // Echo received char to USB serial

    if (c == '\n' || c == '\r') {
      processCommand(command);       // Execute command when end of line received
      command = "";                  // Clear command buffer
    } else {
      command += c;                  // Build command string
    }
  }

  // ---- Periodic Data Transmission ----
  if (millis() - lastSend > 1000) {
    //sensors.sendColourValues();      // Send colour values once per second
    lastSend = millis();
  }
}

// ====== Command Processor ======
void processCommand(String cmd) {
  cmd.trim();                         // Remove whitespace
  cmd.toUpperCase();                 // Normalize to uppercase for comparison

  Serial.print("Received command: ");
  Serial.println(cmd);

  // ---- Command Handlers ----
  if (cmd == "ADD") {
    //sensors.increaseColourThreshold();
  } else if (cmd == "MINUS") {
    //sensors.decreaseColourThreshold();
  } else {
    Serial.println("Unknown command. Use 'ADD' to increase threshold or 'MINUS' to decrease.");
  }
}
