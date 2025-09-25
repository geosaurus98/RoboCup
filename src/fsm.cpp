#include <Arduino.h>
#include "fsm.hpp"

// ====== Global FSM Controller Instances ======
DriveStateController driveStateController;
DetectionStateController detectionStateController;
GoalStateController goalStateController;
harvesterState harvesterCondition;

// ====== FSM Task Runner ======
// Call this in loop/task scheduler to update all state machines
void stateTask() {
    homing.updateBase();
    weightDetector.updateWeightDetection();              // Update weight detection logic
    detectionStateController.updateDetectionState();     // Update detection FSM
    driveStateController.updateDriveState();             // Update drive FSM
    goalStateController.updateGoalState();               // Update goal FSM
    
}

bool DriveStateController::randomiseMovement() {
    if (obstacleDetector.rampFound() || harvesterCondition == harvesterState::reallyStuck) {
        debug.yellowLed();
        return true;
    } else {
        return false;
    }
}

// ====== Drive State Machine ======
void DriveStateController::updateDriveState() {
    unsigned long currentTime = millis();
    auto currentDetectionState = detectionStateController.getCurrentDetectionState();
    
    if (randomiseMovement() || randomising) {
        if (!randomising) {
            randomising = true;
            randomiseStartTime = currentTime;
        }
        
        if (currentTime - randomiseStartTime <= REVERSE_DURATION) {
            currentDriveState = driveState::Reverse;
        } else if (currentTime - randomiseStartTime <= TURN_DURATION) {
            currentDriveState = driveState::Rotate;
        } else {
            randomising = false;
        }
        return;
    }
    

    // Start reversing on collision
    if (currentDetectionState == detectionState::collision && !reversing) {
        reversing = true;
        reverseStartTime = currentTime;
    }

    // Handle reversing logic
    if (reversing) {
        currentDriveState = driveState::Reverse;
        if (currentTime - reverseStartTime >= REVERSE_DURATION) {
            failSafe.reverseCountIncrement();
            reversing = false;
        }
        return;  // Skip rest while reversing
    }

    // Determine drive state based on detection
    switch (currentDetectionState) {
        case detectionState::homeBase:
            if (sorter.getWeightCount() > 0) {  
                if (navigation.rotateToAngle(START_HEADING)) {  
                    currentDriveState = driveState::Stop;  
                    
                    if (!obstacleDetector.wallToRear()) {
                        sorter.dumpWeight();
                    } else {
                        currentDriveState = driveState::Forward;
                    }
                } else {
                    currentDriveState = driveState::Rotate;
                }
            } else {  
                currentDriveState = driveState::Normal; 
            }
            break;
        case detectionState::wallClose:
            currentDriveState = driveState::Rotate;
            break;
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

    if (homing.atHomeBase()) {
        currentDetectionState = detectionState::homeBase;
        return;
    }

    // Finite State Transitions
    switch (currentDetectionState) {
        case detectionState::homeBase:
            if (homing.atHomeBase()) {
                currentDetectionState = detectionState::homeBase;
            } else {
                currentDetectionState = detectionState::scanning;
            }
            
            break;
        case detectionState::scanning:
            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
            } else if (weightDetector.weightDetectedSide()) {
                currentDetectionState = detectionState::weightDetectedSide;
            }
            break;

        case detectionState::weightDetectedFront:
            if (weightDetector.detectionTimeoutFront()) {
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::weightDetectedSide:
            //debug.yellowLed();
            // Trigger rotation based on which sensor detected side weight
            if (weightDetector.getDetectingSensor(0)) {
                navigation.rotateByAngle(70);
            } else if (weightDetector.getDetectingSensor(3)) {
                navigation.rotateByAngle(-70);
            }
            
            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
        
            } else if (navigation.headingReached() || weightDetector.detectionTimeoutSide()) {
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

void GoalStateController::updateGoalState() {
    auto currentDetection = detectionStateController.getCurrentDetectionState();
    if (currentDetection == detectionState::weightDetectedFront || currentDetection == detectionState::weightDetectedSide) {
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

void GoalStateController::handleReturnHome() {
    if (!returningHome) {
        navigation.returnHome();
        returningHome = true;
    }

    if (homing.atHomeBase()) {
        returningHome = false;
        navigation.setDesiredHeading(START_HEADING);
        
    }
}