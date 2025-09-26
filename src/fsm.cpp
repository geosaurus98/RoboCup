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
            
            // Start side turn if not already turning
            if (!turningToSide) {
                turningToSide = true;
                sideTurnStartTime = currentTime;
                
                // Set target heading based on current heading and sensor detection
                int currentHeading = navigation.getCurrentHeading();
                
                // More robust sensor checking - check if ANY side sensor is detecting
                bool leftSideDetecting = weightDetector.getDetectingSensor(0);
                bool rightSideDetecting = weightDetector.getDetectingSensor(3);
                
                // Determine turn direction and set target heading
                if (leftSideDetecting && !rightSideDetecting) {  // Only left side sensor
                    currentDriveState = driveState::TurnRight;  // Turn toward the weight
                    sideTurnTargetHeading = currentHeading + SIDE_TURN_ANGLE;
                } else if (rightSideDetecting && !leftSideDetecting) {  // Only right side sensor
                    currentDriveState = driveState::TurnLeft;   // Turn toward the weight
                    sideTurnTargetHeading = currentHeading - SIDE_TURN_ANGLE;
                } else if (leftSideDetecting && rightSideDetecting) {  // Both sides - go with left
                    currentDriveState = driveState::TurnRight;  // Turn toward left weight
                    sideTurnTargetHeading = currentHeading + SIDE_TURN_ANGLE;
                } else {
                    // No specific sensor - shouldn't happen, but default to small right turn
                    currentDriveState = driveState::TurnRight;
                    sideTurnTargetHeading = currentHeading + (SIDE_TURN_ANGLE / 2);
                }
                
                // Normalize target heading to [-180, 180] range
                if (sideTurnTargetHeading > 180) {
                    sideTurnTargetHeading -= 360;
                } else if (sideTurnTargetHeading < -180) {
                    sideTurnTargetHeading += 360;
                }
            } else {
                // Check if turn is complete (heading reached OR timeout)
                int currentHeading = navigation.getCurrentHeading();
                int headingError = abs(currentHeading - sideTurnTargetHeading);
                
                // Handle wrap-around case (e.g., target -170, current 170)
                if (headingError > 180) {
                    headingError = 360 - headingError;
                }
                
                bool headingReached = headingError < 15;  // Increased tolerance to 20 degrees
                bool timeoutReached = (currentTime - sideTurnStartTime) >= SIDE_TURN_TIMEOUT;
                
                if (headingReached || timeoutReached) {
                    turningToSide = false;
                    currentDriveState = driveState::Normal;
                }
            }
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
            // Reset side turning when entering scanning
            debug.redLed();
            driveStateController.resetSideTurning();
            
            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
            } else if (weightDetector.weightDetectedSide()) {
                currentDetectionState = detectionState::weightDetectedSide;
            }
            break;

        case detectionState::weightDetectedFront:
            debug.greenLed();
            if (weightDetector.detectionTimeoutFront()) {
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::weightDetectedSide:
            debug.yellowLed();
            if (weightDetector.weightDetectedFront()) {
                currentDetectionState = detectionState::weightDetectedFront;
            } else if (weightDetector.detectionTimeoutSide() && 
                       driveStateController.getCurrentDriveState() != driveState::TurnLeft && 
                       driveStateController.getCurrentDriveState() != driveState::TurnRight) {
                // Only timeout if we're NOT currently turning for a side weight
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::collision:
            if (!obstacleDetector.collisionDetected()) {
                currentDetectionState = detectionState::scanning;
            }
            break;

        case detectionState::wallClose:
            debug.redLed();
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

void DriveStateController::resetSideTurning() {
    turningToSide = false;
    sideTurnTargetHeading = 0;  // Reset target heading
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