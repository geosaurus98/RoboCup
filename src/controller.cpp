#include <Arduino.h>
#include "controller.hpp"

// ====== Global Controller Instance ======
Controller controller;

// ====== Main Update Function ======
void Controller::update() {
    controller.calculateError();
    controller.calculateSmoothedError();
    controller.calculateOutput();
    controller.calculateTurnDirection();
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
        default:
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
            leftSideError  = sensors.getTargetSensor(0);
            rightSideError = sensors.getTargetSensor(2);

            // Flip error values if both high (weight in middle?)
            if (leftSideError > INVERT_THRESHOLD && rightSideError > INVERT_THRESHOLD) {
                std::swap(leftSideError, rightSideError);
            }

            // Force right turn if side-detected
            if (currentDetection == detectionState::weightDetectedSide) {
                currentTurnDirection = turnDirection::right;
                return;
            }
            break;
        }

        case goalState::avoidWall: {
            rotating = (currentDrive == driveState::Rotate);

            // Decide rotation direction if in rotation mode
            if (rotating) {
                int minSensorIndex = sensors.minSensorIndex();

                if (minSensorIndex == 0 && sensors.getDistanceSensor(1) > CLEAR_DISTANCE_THRESHOLD) {
                    currentTurnDirection = turnDirection::left;
                    return;
                } else if (minSensorIndex == 3 && sensors.getDistanceSensor(2) > CLEAR_DISTANCE_THRESHOLD) {
                    currentTurnDirection = turnDirection::right;
                    return;
                }
            }

            // Wall-following error calculation
            leftSideError  = calculateProximity(0) + calculateProximity(1);
            rightSideError = calculateProximity(2) + calculateProximity(3);
            break;
        }

        case goalState::gotoHeading: {
            leftSideError  = navigation.getCurrentHeading();
            rightSideError = navigation.getDesiredHeading();
            break;
        }
    }

    // Final turn decision
    currentTurnDirection = (leftSideError < rightSideError)
        ? turnDirection::right
        : turnDirection::left;
}

// ====== Accessor Methods ======
int32_t Controller::getSmoothedError() { return smoothedError; }
int32_t Controller::getError()         { return error; }
int32_t Controller::getOutput()        { return output; }
turnDirection Controller::getTurnDirection() { return currentTurnDirection; }

// ====== Error Calculators by Goal ======

// -- Pickup weight logic (target sensor-based) --
int32_t Controller::getPickupWeightError() {
    int32_t left  = sensors.getTargetSensor(0);
    int32_t right = sensors.getTargetSensor(2);
    return (left + right) * WEIGHT_DETECTION_SCALER;
}

// -- Wall avoidance logic (weighted sensor error) --
int32_t Controller::getWallProximityError() {
    int32_t sum = 0;
    int32_t maxSensor = 0;

    // If middle sensors are strongest, reduce their effect
    if (sensors.maxSensorIndex() == 1 || sensors.maxSensorIndex() == 2) {
        maxSensor = sensors.maxSensor() * MAX_SENSOR_SCALER;
    }

    for (int i = 0; i < SENSOR_COUNT; i++) {
        sum += controller.calculateProximity(i) * weights[i] - maxSensor;
    }

    return sum;
}

// -- Heading alignment logic --
int32_t Controller::getHeadingError() {
    double current = abs(navigation.getCurrentHeading());
    double desired = abs(navigation.getDesiredHeading());
    return abs(desired - current) * HEADING_SCALER;
}
