#ifndef NAVIGATION_H
#define NAVIGATION_H

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "weightDetection.hpp"

// ====== Navigation Class Declaration ======
// Handles heading tracking and rotation logic
class Navigation {
private:
    // ---- Tolerance ----
    #define HEADING_TOLERANCE 30  // Acceptable error in degrees

    // ---- Heading States ----
    int currentHeading;    // Current heading from IMU
    int desiredHeading;    // Desired heading target

public:
    // ---- Setup ----
    void setup();                        // Initialize navigation system

    // ---- Heading Control ----
    void setDesiredHeading(int heading); // Set target heading
    void readHeading();                  // Update current heading from IMU

    // ---- Accessors ----
    int getCurrentHeading();
    int getDesiredHeading();
    bool headingReached();               // Returns true if within tolerance
    bool rotateByAngle(int angle);       // Adjust desired heading by angle
    bool rotateToAngle(int angle);
    void enemyToHomeBase();
    void returnHome();
};

// ====== Global Navigation Instance ======
extern Navigation navigation;

// ====== Main Navigation Task ======
void navigationTask();

#endif  // NAVIGATION_H
