#include "navigation.hpp"

// ====== Global Instance ======
Navigation navigation;

// ====== Periodic Task ======
void navigationTask() {
    navigation.readHeading();  // Update heading from sensor
}

// ====== Setup ======
void Navigation::setup() {
    desiredHeading = 0;
}

// ====== IMU Reading and Normalization ======
void Navigation::readHeading() {
    currentHeading = sensors.readIMUHeading();

    // Convert to range [-180, 180]
    if (currentHeading > 180) {
        currentHeading -= 360;
    }
}

// ====== Set Desired Heading ======
void Navigation::setDesiredHeading(int heading) {
    desiredHeading = heading;
}

// ====== Getters ======
int Navigation::getCurrentHeading() {
    return currentHeading;
}

int Navigation::getDesiredHeading() {
    // Normalize to [-180, 180] if needed
    if (desiredHeading > 180) {
        desiredHeading -= 360;
    } 
    return desiredHeading;
}

// ====== Heading Matching Check ======
bool Navigation::headingReached() {
    int diff = currentHeading - desiredHeading;
    // Normalize diff to [-180, 180]
    if (diff > 180) diff -= 360;
    if (diff < -180) diff += 360;
    return abs(diff) < HEADING_TOLERANCE;
}

// ====== Rotate Relative to Current Heading ======
bool Navigation::rotateByAngle(int angle) {
    int target = currentHeading + angle;
    if (target > 180) target -= 360;
    if (target < -180) target += 360;
    setDesiredHeading(target);
    return headingReached();
}

