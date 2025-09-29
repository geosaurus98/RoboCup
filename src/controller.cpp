#include <Arduino.h>
#include "controller.hpp"

// ====== Global Controller Instance ======
Controller controller;

// ====== Main Update Function ======
void Controller::update() {
    calculateError();
    calculateSmoothedError();
    calculateOutput();
    calculateTurnDirection();
}

// ====== Helper: Calculate Sensor Proximity ======
int32_t Controller::calculateProximity(int index) {
    return SET_POINT - sensors.getDistanceSensor(index);
}

// ====== Calculate Overall Error Based on Goal State ======
void Controller::calculateError() {
    auto goalState = goalStateController.getCurrentGoalState();
    error = 0;
    switch (goalState) {
        case goalState::pickupWeight:
            error = getPickupWeightError();
            break;
        case goalState::avoidWall:
            error = getWallProximityError();
            break;
        case goalState::gotoHeading:
            error = getHeadingError();
            break;
    }
}

// ====== Smooth the Error (EMA Filter) ======
void Controller::calculateSmoothedError() {
    smoothedError = ALPHA * error + (1 - ALPHA) * smoothedError;
}

// ====== Calculate Final Output (e.g., Turn Speed) ======
void Controller::calculateOutput() {
    output = Kp * smoothedError;
}

// ====== Determine Which Direction to Turn ======
void Controller::calculateTurnDirection() {
    auto currentGoal      = goalStateController.getCurrentGoalState();
    auto currentDrive     = driveStateController.getCurrentDriveState();
    auto currentDetection = detectionStateController.getCurrentDetectionState();

    // If currently rotating, maintain rotation direction until done
    if (rotating) {
        rotating = (currentDrive == driveState::Rotate);
        return;
    }

    switch (currentGoal) {
        case goalState::pickupWeight: {
            //debug.greenLed();
            if (weightDetector.weightDetectedFront()) {
                leftSideError  = sensors.getTargetSensor(2);
                rightSideError = sensors.getTargetSensor(4);

                if (leftSideError > INVERT_THRESHOLD && rightSideError > INVERT_THRESHOLD) {
                    std::swap(leftSideError, rightSideError);
                }
            }
            break;
        }

        case goalState::avoidWall: {
            //debug.redLed();
            rotating = (currentDrive == driveState::Rotate);

            if (rotating) {
                int minSensorIndex = sensors.minSensorIndex();
                if (sensors.getDistanceSensor(1) < CLOSE_THRESHOLD) {
                    currentTurnDirection = turnDirection::left;
                    return;
                } else if (sensors.getDistanceSensor(4) < CLOSE_THRESHOLD) {
                    currentTurnDirection = turnDirection::right;
                    return;
                }

                if (minSensorIndex == 1 && sensors.getDistanceSensor(2) > CLEAR_DISTANCE_THRESHOLD) {
                    currentTurnDirection = turnDirection::left;
                    return;
                } else if (minSensorIndex == 4 && sensors.getDistanceSensor(3) > CLEAR_DISTANCE_THRESHOLD) {
                    currentTurnDirection = turnDirection::right;
                    return;
                }
            }
            

            if (obstacleDetector.inCorridor()) {
                leftSideError = calculateProximity(0) + calculateProximity(1);
                rightSideError = calculateProximity(5)  + calculateProximity(4);
                
                //debug.redLed();
            } else {
                
                leftSideError  = calculateProximity(0) + calculateProximity(1) + calculateProximity(2);
                rightSideError = calculateProximity(3) + calculateProximity(4) + calculateProximity(5);
                //debug.greenLed();
            }

            if (abs(leftSideError - rightSideError) < TURN_TOLERANCE && currentDetection != detectionState::wallClose) {
                //debug.yellowLed();
                currentTurnDirection = turnDirection::forward;  
                return;
            }
            break;
        }

        case goalState::gotoHeading: {
            //debug.yellowLed();
            // Get current and desired headings
            int currentHeading = navigation.getCurrentHeading();
            int desiredHeading = navigation.getDesiredHeading();
            
            // Calculate the difference
            int headingDifference = desiredHeading - currentHeading;
            
            // Normalize to [-180, 180] range for shortest path
            if (headingDifference > 180) {
                headingDifference -= 360;
            } else if (headingDifference < -180) {
                headingDifference += 360;
            }
            
            // Determine turn direction based on shortest path
            if (abs(headingDifference) < 10) {  // Close enough to target heading
                currentTurnDirection = turnDirection::forward;
            } else {
                // Check for walls on the side of the intended turn direction
                bool leftSideBlocked = sensors.getDistanceSensor(0) < 300 || sensors.getDistanceSensor(1) < 300;  // Left side sensors
                bool rightSideBlocked = sensors.getDistanceSensor(5) < 300 || sensors.getDistanceSensor(4) < 300; // Right side sensors

                // Determine the natural shortest turn direction
                bool shortestTurnRight = headingDifference > 0;
                
                if (shortestTurnRight) {
                    // Want to turn right, but check if right side is blocked
                    if (rightSideBlocked && !leftSideBlocked) {
                        // Right side blocked, use longer path (turn left)
                        currentTurnDirection = turnDirection::left;
                    } else {
                        // Right side clear or both blocked, use shortest path (turn right)
                        currentTurnDirection = turnDirection::right;
                    }
                } else {
                    // Want to turn left, but check if left side is blocked
                    if (leftSideBlocked && !rightSideBlocked) {
                        // Left side blocked, use longer path (turn right)
                        currentTurnDirection = turnDirection::right;
                    } else {
                        // Left side clear or both blocked, use shortest path (turn left)
                        currentTurnDirection = turnDirection::left;
                    }
                }
            }
            
            return;
            break;
        }
    }

    // Final turn decision
    if (leftSideError < rightSideError) {
        currentTurnDirection = turnDirection::right;
    } else {
        currentTurnDirection = turnDirection::left;
    }
}

// ====== Accessor Methods ======
int32_t Controller::getSmoothedError() { return smoothedError; }
int32_t Controller::getError()         { return error; }
int32_t Controller::getOutput()        { return output; }
turnDirection Controller::getTurnDirection() { return currentTurnDirection; }

// ====== Error Calculators by Goal ======

// -- Pickup weight logic (target sensor-based) --
int32_t Controller::getPickupWeightError() {
    int32_t left  = sensors.getTargetSensor(2);
    int32_t right = sensors.getTargetSensor(4);
    return (left + right) * WEIGHT_DETECTION_SCALER;
}

// -- Wall avoidance logic (weighted sensor error) --
int32_t Controller::getWallProximityError() {
    int32_t sum = 0;
    for (int i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        sum += controller.calculateProximity(i) * weights[i]; 
    }
    return sum;
}

// -- Heading alignment logic --
int32_t Controller::getHeadingError() {
    int current = navigation.getCurrentHeading();
    int desired = navigation.getDesiredHeading();
    
    // Calculate the shortest angle difference
    int headingDifference = desired - current;
    
    // Normalize to [-180, 180] range for shortest path
    if (headingDifference > 180) {
        headingDifference -= 360;
    } else if (headingDifference < -180) {
        headingDifference += 360;
    }
    
    // Return absolute error scaled for PID control
    return abs(headingDifference) * HEADING_SCALER;
}

int32_t Controller::getWallError() {
    int32_t leftSide = sensors.getDistanceSensor(0);
    int32_t rightSide = sensors.getDistanceSensor(5);
    if (leftSide < rightSide) {
        return (600 - leftSide) * 35;
    } else {
        return (600 - rightSide) * 35;
    }


}
