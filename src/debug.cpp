#include <Arduino.h>
#include "debug.hpp"
#include "fsm.hpp"

// ====== Global Instance ======
Debug debug;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire1, OLED_RESET);

// ====== Debug Task Loop ======
void debugTask() {
    //debug.printDistanceSensors();
    //debug.printTargetSensors();

    //debug.printError();
    //debug.printOutput();
    //debug.printMotorSpeeds();

    //debug.printRearTOF();

    //debug.printDriveState();
    // debug.printDetectionState();
    // debug.printGoalState();
    // debug.printTurnDirection();

    debug.printSwitch();
    // debug.printTargetDifference();
    debug.printAcceleration();
    debug.printGravity();
    debug.printRotation();

    //debug.printHeading();
    //debug.printDetectingSensors();
    //debug.printInductive();

    //debug.printSortingState();
    //debug.printWeightCount();
    debug.displayTask();
    // debug.ledOff();
    //debug.displayTask();
    debug.ledOff();
    Serial.println();
}
void Debug::displaySetup() {
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("SSD1306 initialization failed"));
    for (;;);  // Stop here if display didn’t initialize
  }

  // Clear the buffer
  display.clearDisplay();

  display.setTextSize(1);             // small text
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);              // top-left corner
  display.println(F("Hello, OLED!"));
  display.display();  
}

void Debug::displayTask() {
    display.clearDisplay(); 
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);

    displayHeading();
    
    //displayDetectingSensor();
    
    //displayColour();
    displayTargetSensors();
    displayDistanceSensors();
    display.display();        
}

void Debug::displayColour() {
    Colour c = colourSensor.getCurrentColour();
    display.print("R: ");
    display.print(c.normRed, 1);   
    display.print(" G: ");
    display.print(c.normGreen, 1);
    display.print(" B: ");
    display.print(c.normBlue, 1);
}

void Debug::displayDetectingSensor() {
    display.print(" L: ");
    display.print(weightDetector.getDetectingSensor(0));
    display.print(" FL: ");
    display.print(weightDetector.getDetectingSensor(1));
    display.print(" FR: ");
    display.print(weightDetector.getDetectingSensor(2));
    display.print(" R: ");
    display.print(weightDetector.getDetectingSensor(3));
}

void Debug::displayHeading() {
    display.print(" H:");
    display.print(navigation.getCurrentHeading());
    display.print(" DH:");
    display.print(navigation.getDesiredHeading());
    display.print("| ");
}

void Debug::displayTargetSensors() {
    display.print("T:");
    for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
        display.print(sensors.getTargetSensor(i));
        display.print(" ");
    }
    display.print("| ");
}

void Debug::displayDistanceSensors() {
    display.print("D:");
    for (int i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        display.print(sensors.getDistanceSensor(i));
        display.print(" ");
    }
    display.print("| ");
}

// ====== LED Setup and Control ======
void Debug::ledSetup() {
    pinMode(GREEN_LED_PIN, OUTPUT);
    pinMode(YELLOW_LED_PIN, OUTPUT);
    pinMode(RED_LED_PIN, OUTPUT);

    FastLED.setBrightness(BRIGHTNESS);
    ledOff();
}

void Debug::ledOff() {
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(YELLOW_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, LOW);
    FastLED.show();
}

void Debug::greenLed() {
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(YELLOW_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, HIGH);
    FastLED.show();
}

void Debug::redLed() {
    digitalWrite(RED_LED_PIN, HIGH);
    digitalWrite(YELLOW_LED_PIN, LOW);
    digitalWrite(GREEN_LED_PIN, LOW);
    FastLED.show();
}

void Debug::yellowLed() {
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(YELLOW_LED_PIN, HIGH);
    digitalWrite(GREEN_LED_PIN, LOW);
    FastLED.show();
}

// ====== Sensor Printouts ======
void Debug::printRearTOF() {
    Serial.printf("%ld", sensors.getRearSensor()); 
    Serial.print("|");

}
void Debug::printDistanceSensors() {
    for (int i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        Serial.printf("%5ld", sensors.getDistanceSensor(i)); 
    }
    Serial.print("|");
}

void Debug::printTargetSensors() {
    for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
        Serial.printf("%5ld", sensors.getTargetSensor(i)); 
    }
    Serial.print("|");
}

// ====== Control Values ======
void Debug::printError() {
    Serial.printf("E:%+6ld SE:%+6ld | ", controller.getError(), controller.getSmoothedError());
}

void Debug::printOutput() {
    Serial.printf("O:%+6ld | ", controller.getOutput());
}

// ====== Movement and State Info ======
void Debug::printMotorSpeeds() {
    int leftPWM = movement.getLeftMotorSpeed();
    int rightPWM = movement.getRightMotorSpeed();
    
    int leftPercent = (leftPWM - 1500) * 100 / 500;
    int rightPercent = (rightPWM - 1500) * 100 / 500;

    Serial.printf("L:%4d (%+4d%%) R:%4d (%+4d%%) | ",
                  leftPWM, leftPercent, rightPWM, rightPercent);
}

void Debug::printDriveState() {
    const char* stateStr = driveStateController.driveStateToString(
        driveStateController.getCurrentDriveState());
    Serial.printf("Drive:%-6s | ", stateStr);  
}

void Debug::printDetectionState() {
    const char* stateStr = detectionStateController.detectionStateToString(
        detectionStateController.getCurrentDetectionState());
    Serial.printf("Detect:%-9s | ", stateStr);
}

void Debug::printGoalState() {
    const char* stateStr = goalStateController.goalStateToString(
        goalStateController.getCurrentGoalState());
    Serial.printf("Goal:%-12s | ", stateStr);
}

void Debug::printTurnDirection() {
    turnDirection dir = controller.getTurnDirection();
    const char* dirStr;
    if (dir == turnDirection::left) {
        dirStr = "left";
    } else if (dir == turnDirection::right) {
        dirStr = "right";
    } else {
        dirStr = "forward";
    }
    Serial.printf("Dir:%-5s | ", dirStr);  
}

// ====== Additional Diagnostics ======
void Debug::printSwitch() {
    int leftSwitch = sensors.getSwitch(0);
    int rightSwitch = sensors.getSwitch(1);
    int IR = sensors.getSwitch(2);
    int SN = sensors.getSwitch(3);
    Serial.printf("SL:%d SR:%d IR:%d SN:%d| ", leftSwitch, rightSwitch, IR, SN);
}

void Debug::printTargetDifference() {
    Serial.printf("LD:%+6ld RD:%+6ld | ",
        weightDetector.getTargetDifference(true),
        weightDetector.getTargetDifference(false));
}

void Debug::printAcceleration() {
    double ax = sensors.getAccelX();
    double ay = sensors.getAccelY();
    double az = sensors.getAccelZ();  
    Serial.printf("Accl:X=%+6.2f Y=%+6.2f Z=%+6.2f | ", ax, ay, az);
}

void Debug::printGravity() {
    double gx = sensors.getGravityX();
    double gy = sensors.getGravityY();
    double gz = sensors.getGravityZ();
    Serial.printf("Grav:X=%+6.2f Y=%+6.2f Z=%+6.2f | ", gx, gy, gz);
}

void Debug::printRotation() {
    double heading = sensors.getHeading();
    double pitch = sensors.getPitch();
    double roll = sensors.getRoll();  
    Serial.printf("Rot:H=%+6.2f P=%+6.2f R=%+6.2f | ", heading, pitch, roll);
}

void Debug::printHeading() {
    int hdg = navigation.getCurrentHeading(); 
    int dhdg = navigation.getDesiredHeading(); 
    Serial.printf("Head:%3d° Des:%3d°| ", hdg, dhdg);
}

void Debug::printDetectingSensors() {
    Serial.printf("%d %d %d %d| ",
        weightDetector.getDetectingSensor(0),
        weightDetector.getDetectingSensor(1),
        weightDetector.getDetectingSensor(2),
        weightDetector.getDetectingSensor(3));
}

void Debug::printInductive() {
    bool metalDetected = sensors.getInductive();
    const char* str = (metalDetected) ? "Metal" : "Waiting";
    Serial.printf("%-8s | ", str);  
}

// ====== Sorting System ======
void Debug::printSortingState() {
    const char* stateStr = sorter.sortingStateToString(sorter.getCurrentSortingState());
    Serial.printf("Sort:%-6s | ", stateStr);  
}

void Debug::printWeightCount() {
    Serial.printf("%2d Weights| ", sorter.getWeightCount());  
}
