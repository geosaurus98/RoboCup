#ifndef DEBUG_H 
#define DEBUG_H  

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "controller.hpp"
#include "movement.hpp"
#include "weightDetection.hpp"
#include <FastLED.h>
#include "sorting.hpp"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Wire.h"
#include "colour.hpp"

// These define the screen dimensions
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64

// If your module has no external reset pin, use -1
#define OLED_RESET    -1  

// I2C address. Try 0x3C. If no display, check your module might need 0x3D.
#define OLED_ADDR     0x3C

// Create display object
extern Adafruit_SSD1306 display;

// ====== Debug Class Declaration ======
class Debug {
private:
    // ---- LED Control Constants ----
    #define GREEN_LED_PIN    24
    #define YELLOW_LED_PIN   26
    #define RED_LED_PIN      27
    #define NUM_LEDS         3
    #define BRIGHTNESS       200
    #define COLOR_ORDER      GYR
    

    // ---- LED Array ----
    CRGB leds[NUM_LEDS];

public:
    void displaySetup();
    void displayTask();
    void displayDetectingSensor();
    void displayColour();
    void displayHeading();
    void displayTargetSensors();
    void displayDistanceSensors();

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
    void printDetectingSensors();
    void printRearTOF();
    
    // ---- IMU Readings ----
    void printAcceleration();
    void printGravity();
    void printRotation();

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
