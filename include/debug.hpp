#ifndef DEBUG_H 
#define DEBUG_H  

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "controller.hpp"
#include "movement.hpp"
#include "weightDetection.hpp"
#include <FastLED.h>
#include "sorting.hpp"

// ====== Debug Class Declaration ======
class Debug {
private:
    // ---- LED Control Constants ----
    #define GREEN_LED_PIN    32
    #define YELLOW_LED_PIN   31
    #define RED_LED_PIN      30
    #define NUM_LEDS         3
    #define BRIGHTNESS       200
    #define COLOR_ORDER      GYR

    // ---- LED Array ----
    CRGB leds[NUM_LEDS];

public:
    // ---- LED Control ----
    void ledSetup();      // Initialize LED pins and FastLED
    void greenLed();      // Turn on green LED
    void redLed();        // Turn on red LED
    void yellowLed();     // Turn on yellow LED
    void ledOff();        // Turn off all LEDs

    // ---- Sensor Printouts ----
    void printDistanceSensors();
    void printTargetSensors();
    void printUltrasoundSensors();
    void printInductive();
    void printSwitch();
    void printAcceleration();
    void printDetectingSensors();

    // ---- Controller Debugging ----
    void printOutput();
    void printError();
    void printHeading();
    void printTurnDirection();

    // ---- Movement + State ----
    void printMotorSpeeds();
    void printDriveState();
    void printDetectionState();
    void printGoalState();

    // ---- Weight + Sorting ----
    void printTargetDifference();
    void printSortingState();
    void printWeightCount();
};

// ====== Global Debug Instance ======
extern Debug debug;

// ====== Task Runner ======
void debugTask();

#endif  // DEBUG_H
