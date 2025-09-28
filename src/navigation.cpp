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
    return abs(currentHeading - desiredHeading) < HEADING_TOLERANCE;
}

// ====== Rotate Relative to Current Heading ======
bool Navigation::rotateByAngle(int angle) {
    currentHeading = getCurrentHeading();
    setDesiredHeading(currentHeading + angle);
    return headingReached();
}

bool Navigation::rotateToAngle(int angle) {
    setDesiredHeading(angle);
    return headingReached();
}

void Navigation::enemyToHomeBase() {
    // if (homing.getHomeColour() == colourStates::blue) {
    //     setDesiredHeading(90);
    // } else {
    //     setDesiredHeading(-90);
    // }
}


void Navigation::returnHome() {
    ColourType homeColor = homing.getHomeColour();
    if (START_HEADING == 0)
        if (homeColor == ColourType::blue)
            setDesiredHeading(170);
        else {
            setDesiredHeading(-170);
        }
    else {
        if (homeColor == ColourType::blue)
            setDesiredHeading(-110);
        else {
            setDesiredHeading(110);
        }
    }
}