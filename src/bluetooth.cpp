#include "bluetooth.hpp"
#include "failSafe.hpp"

// ====== Global Variables ======
String command = "";                  // Stores incoming Bluetooth command
static unsigned long lastSend = 0;    // Timestamp for throttling outgoing data


// ====== Bluetooth Serial Object ======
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
    sensors.sendIMUValues();
    //colourSensor.sendColourValues();      // Send colour values once per second
    lastSend = millis();
  }
}

// ====== Command Processor ======
void processCommand(String cmd) {
  cmd.trim();          // Remove whitespace
  cmd.toUpperCase();   // Normalize to uppercase

  Serial.print("Received command: ");
  Serial.println(cmd);

  if (cmd == "ADD XY") {
    failSafe.Increase_Grav_Tol();
    Serial.print("GRAV_TOL increased. New value: ");
    Serial.println(failSafe.getGravTolXY());  // if you add a getter
    BT.print("OK: GRAV_TOL=");
    BT.println(failSafe.getGravTolXY());
  } else if (cmd == "MINUS XY") {
    failSafe.Decrease_Grav_Tol();
    Serial.print("GRAV_TOL decreased. New value: ");
    Serial.println(failSafe.getGravTolXY());
    BT.print("OK: GRAV_TOL=");
    BT.println(failSafe.getGravTolXY());
  } else if (cmd == "ADD Z") {
    failSafe.Increase_GravZ_Tol();
    Serial.print("GRAVZ_TOL increased. New value: ");
    Serial.println(failSafe.getGravTolZ());  // if you add a getter
    BT.print("OK: GRAVZ_TOL=");
    BT.println(failSafe.getGravTolZ());
  } else if (cmd == "MINUS Z") {
    failSafe.Decrease_GravZ_Tol();
    Serial.print("GRAVZ_TOL decreased. New value: ");
    Serial.println(failSafe.getGravTolZ());
    BT.print("OK: GRAVZ_TOL=");
    BT.println(failSafe.getGravTolZ());
  } else if (cmd == "ADD QUIET") {
    failSafe.Increase_quietneeded();
    Serial.print("QUIET_NEEDED increased. New value: ");
    Serial.println(failSafe.getQuietNeeded());  // if you add a getter
    BT.print("OK: QUIET_NEEDED=");
    BT.println(failSafe.getQuietNeeded());
  } else if (cmd == "MINUS QUIET") {
    failSafe.Decrease_quietneeded();
    Serial.print("QUIET_NEEDED decreased. New value: ");
    Serial.println(failSafe.getQuietNeeded());
    BT.print("OK: QUIET_NEEDED=");
    BT.println(failSafe.getQuietNeeded());
  } else {
    Serial.println("Unknown command");
    BT.println("ERR: Unknown command");
  }
}
