#include <Arduino.h>
#include "fsm.hpp"

// ====== Global FSM Controller Instances ======
DriveStateController driveStateController;
DetectionStateController detectionStateController;
GoalStateController goalStateController;

// ====== FSM Task Runner ======
// Call this in loop/task scheduler to update all state machines
void stateTask() {
    weightDetector.updateWeightDetection();              // Update weight detection logic
    detectionStateController.updateDetectionState();     // Update detection FSM
    driveStateController.updateDriveState();             // Update drive FSM
    goalStateController.updateGoalState();               // Update goal FSM
}

// ====== Drive State Machine ======
void DriveStateController::updateDriveState() {
    unsigned long currentTime = millis();
    auto currentDetectionState = detectionStateController.getCurrentDetectionState();

    // Start reversing on collision
    if (currentDetectionState == detectionState::collision && !reversing) {
        reversing = true;
        reverseStartTime = currentTime;
    }

    // Handle reversing logic
    if (reversing) {
        currentDriveState = driveState::Reverse;
        if (currentTime - reverseStartTime >= REVERSE_DURATION) {
            reversing = false;
        }
        return;  // Skip rest while reversing
    }

    // Determine drive state based on detection
    switch (currentDetectionState) {
        case detectionState::wallClose:
        case detectionState::weightDetectedSide:
            currentDriveState = driveState::Rotate;
            break;
        case detectionState::weightDetectedFront:
            currentDriveState = driveState::Normal;
            break;
        default:
            currentDriveState = driveState::Normal;
            break;
    }
}

// ====== Detection State Machine ======
void DetectionStateController::updateDetectionState() {
    // Priority 1: Check for collision
    if (obstacleDetector.collisionDetected()) {
        currentDetectionState = detectionState::collision;
        return;
    }

    // Priority 2: Wall proximity
    if (obstacleDetector.wallTooClose()) {
        currentDetectionState = detectionState::wallClose;
        return;
    }

    // Finite State Transitions
    switch (currentDetectionState) {
        case detectionState::scanning:
            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
            } else if (weightDetector.weightDetectedSide()) {
                currentDetectionState = detectionState::weightDetectedSide;
            }
            break;

        case detectionState::weightDetectedFront:
            // Stay in this state until condition changes
            break;

        case detectionState::weightDetectedSide:
            // Trigger rotation based on which sensor detected side weight
            if (weightDetector.getDetectingSensor(0)) {
                navigation.rotateByAngle(60);
            } else if (weightDetector.getDetectingSensor(3)) {
                navigation.rotateByAngle(-60);
            }

            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
            } else if (navigation.headingReached()) {
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::collision:
            if (!obstacleDetector.collisionDetected()) {
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::wallClose:
            if (!obstacleDetector.wallTooClose()) {
                currentDetectionState = detectionState::scanning;
            }
            break;
    }
}

// ====== Goal State Machine ======
void GoalStateController::updateGoalState() {
    auto currentDetection = detectionStateController.getCurrentDetectionState();

    if (currentDetection == detectionState::weightDetectedFront ||
        currentDetection == detectionState::weightDetectedSide) {
        currentGoalState = goalState::pickupWeight;
    } else {
        currentGoalState = goalState::avoidWall;
    }
}

// ====== Getters ======
goalState GoalStateController::getCurrentGoalState() {
    return currentGoalState;
}

detectionState DetectionStateController::getCurrentDetectionState() {
    return currentDetectionState;
}

driveState DriveStateController::getCurrentDriveState() {
    return currentDriveState;
}
