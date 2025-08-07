#include <Arduino.h>
#include "debug.hpp"
#include "fsm.hpp"

// ====== Global Instance ======
Debug debug;

// ====== Debug Task Loop ======
void debugTask() {
    debug.printDistanceSensors();
    debug.printTargetSensors();
    debug.printUltrasoundSensors();

    debug.printError();
    //debug.printOutput();
    debug.printMotorSpeeds();

    // debug.printDriveState();
    // debug.printDetectionState();
    // debug.printGoalState();
    debug.printTurnDirection();

    debug.printSwitch();
    // debug.printTargetDifference();
    // debug.printAcceleration();
    // debug.printHeading();
    // debug.printDetectingSensors();
    debug.printInductive();

    debug.printSortingState();
    debug.printWeightCount();

    Serial.println();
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
void Debug::printDistanceSensors() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        Serial.printf("%5ld", sensors.getDistanceSensor(i)); 
    }
    Serial.print("|");
}

void Debug::printUltrasoundSensors() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        Serial.printf("%5ld", sensors.getUltrasoundSensor(i)); 
    }
    Serial.print("|");
}

void Debug::printTargetSensors() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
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
    const char* dirStr = (dir == turnDirection::left) ? "left" : "right";
    Serial.printf("Dir:%-5s | ", dirStr);  
}

// ====== Additional Diagnostics ======
void Debug::printSwitch() {
    int leftSwitch = sensors.getSwitch(0);
    int rightSwitch = sensors.getSwitch(1);
    Serial.printf("SL:%d SR:%d| ", leftSwitch, rightSwitch);
}

void Debug::printTargetDifference() {
    Serial.printf("LD:%+6ld RD:%+6ld | ",
        weightDetector.getTargetDifference(true),
        weightDetector.getTargetDifference(false));
}

void Debug::printAcceleration() {
    double ax = sensors.getAccelX();  
    Serial.printf("Accl:%+6.2f | ", ax);
}

void Debug::printHeading() {
    int hdg = navigation.getCurrentHeading(); 
    int dhdg = navigation.getDesiredHeading(); 
    Serial.printf("Head:%3d° Des:%3d°| ", hdg, dhdg);
}

void Debug::printDetectingSensors() {
    Serial.printf("%d %d %d | ",
        weightDetector.getDetectingSensor(0),
        weightDetector.getDetectingSensor(1),
        weightDetector.getDetectingSensor(2));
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
