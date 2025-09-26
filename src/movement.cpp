#include <Arduino.h>
#include "movement.hpp"

// ====== Global Movement Instance ======
Movement movement;
harvesterState harvesterCondtion;

// ====== Movement Task ======
// Call this periodically to update movement-related components
void movementTask() {
    controller.update();
    movement.driveMotors();
    movement.harvesterMotor();
    movement.harvesterJam();
}

// ====== Setup Servos and Motors ======
void Movement::setup() {
    leftMotor.attach(leftPin);  
    rightMotor.attach(rightPin);
    harvester.attach(harvesterPin);
    leftServo.attach(leftServoPin);
    rightServo.attach(rightServoPin);
    gateServo.attach(gateServoPin);

    // Reset arm servos
    leftServo.write(LEFT_SERVO_RESET);
    rightServo.write(RIGHT_SERVO_RESET);

    // Close gate initially
    closeGate(); 
}

// ====== Main Drive Motor Control ======
void Movement::driveMotors() {
    // Skip motor control if currently wiggling during dump
    if (isWiggling) {
        return;
    }
    
    turnDirection currentTurnDirection = controller.getTurnDirection();
    driveState currentDriveState = driveStateController.getCurrentDriveState();
    int32_t output = controller.getOutput();    
    
    switch (currentDriveState) {
        case driveState::Stop:
            leftMotorSpeed  = STATIONARY;
            rightMotorSpeed = STATIONARY;
            break;
        case driveState::Reverse:
            leftMotorSpeed  = BASE_SPEED_REVERSE;
            rightMotorSpeed = BASE_SPEED_REVERSE;
            break;

        case driveState::Rotate:
            if (currentTurnDirection == turnDirection::left) {
                leftMotorSpeed  = BASE_SPEED_REVERSE;
                rightMotorSpeed = BASE_SPEED_FORWARD; 
            } else {
                leftMotorSpeed  = BASE_SPEED_FORWARD;
                rightMotorSpeed = BASE_SPEED_REVERSE;
            }
            break;
            
        case driveState::TurnLeft:
            // Direct left turn for side weight detection
            leftMotorSpeed  = BASE_SPEED_REVERSE;
            rightMotorSpeed = BASE_SPEED_FORWARD;
            break;
            
        case driveState::TurnRight:
            // Direct right turn for side weight detection
            leftMotorSpeed  = BASE_SPEED_FORWARD;
            rightMotorSpeed = BASE_SPEED_REVERSE;
            break;

        case driveState::Forward:
            leftMotorSpeed  = BASE_SPEED_FORWARD;
            rightMotorSpeed = BASE_SPEED_FORWARD;
            break;

        default:  // driveState::Normal
            if (currentTurnDirection == turnDirection::left) {
                leftMotorSpeed  = BASE_SPEED_FORWARD - output;
                rightMotorSpeed = BASE_SPEED_FORWARD + output;
            } else if (currentTurnDirection == turnDirection::right) {
                leftMotorSpeed  = BASE_SPEED_FORWARD + output;
                rightMotorSpeed = BASE_SPEED_FORWARD - output;
            } else {
                leftMotorSpeed  = BASE_SPEED_FORWARD;
                rightMotorSpeed = BASE_SPEED_FORWARD;
            }
            break;
    }

    // Send PWM signals to motors (clamped to safe range)
    leftMotor.writeMicroseconds(clampSpeed(leftMotorSpeed)); 
    rightMotor.writeMicroseconds(clampSpeed(rightMotorSpeed)); 
}

// ====== Harvester Motor and Auxiliary Servo Control ======
void Movement::harvesterMotor() {
    if (harvesterCondition == harvesterState::stuck || harvesterCondition == harvesterState::reallyStuck) {
        harvester.writeMicroseconds(REVERSE_HARVESTER_SPEED);
    } else {
        harvester.writeMicroseconds(HARVESTER_SPEED);
    }
}

void Movement::harvesterJam() {
    unsigned long currentTime = millis();

    if (sensors.getSwitch(0) || sensors.getSwitch(1) || harvesterCondition == harvesterState::reallyStuck) {
        if (!switchPressedBefore) {
            switchPressedBefore = true;
            upStartTime = currentTime;
        }
        unsigned long elapsed = currentTime - upStartTime;
        if (elapsed >= 9000) {
            switchPressedBefore = false;
            reversing = false;
            harvesterCondition = harvesterState::free;
            debug.redLed();
        } else if (elapsed >= 6000) {
            reversing = true;
            harvesterCondition = harvesterState::reallyStuck;
            debug.greenLed();
        }
        else if (elapsed >= 3000) {
            reversing = true;
            harvesterCondition = harvesterState::stuck;
        }
        else {
            reversing = false;
        }
    }
    else {
        switchPressedBefore = false;
        reversing = false;
        harvesterCondition = harvesterState::free;
    }
}

// ====== Arm Servo Control ======
void Movement::leftServoMove(int angle) {
    leftServo.write(angle);  
}

void Movement::rightServoMove(int angle) {
    rightServo.write(angle); 
}

// ====== Gate Control ======
void Movement::openGate() {
    gateServo.write(90);  // Open position
}

void Movement::closeGate() {
    gateServo.write(0);   // Closed position
}

// ====== Wiggle for Dumping ======
void Movement::wiggleDump() {
    static unsigned long wiggleStartTime = 0;
    unsigned long currentTime = millis();
    
    // Initialize timing on first call
    if (wiggleStartTime == 0) {
        wiggleStartTime = currentTime;
        isWiggling = true;
    }
    
    unsigned long elapsed = currentTime - wiggleStartTime;
    
    // New sequence: Left for 500ms, then Right for 1000ms (total 1500ms)
    if (elapsed < 500) {
        // Slow turn left for 500ms
        leftMotorSpeed = 1100;   // Slower left turn
        rightMotorSpeed = 1900;  // Slower right motor forward
    } else if (elapsed < 1500) {
        // Slow turn right for 1000ms
        leftMotorSpeed = 1900;   // Slower left motor forward
        rightMotorSpeed = 1100;  // Slower right turn
    } else {
        // Wiggle complete - stop movement
        leftMotorSpeed = STATIONARY;
        rightMotorSpeed = STATIONARY;
        isWiggling = false;
        wiggleStartTime = 0;  // Reset for next use
        return;
    }
    
    // Send PWM signals directly during wiggle
    leftMotor.writeMicroseconds(clampSpeed(leftMotorSpeed));
    rightMotor.writeMicroseconds(clampSpeed(rightMotorSpeed));
}

// ====== Utility Functions ======
bool Movement::getIsWiggling() const {
    return isWiggling;
}

void Movement::stopWiggling() {
    isWiggling = false;
}

int32_t Movement::clampSpeed(int32_t speed) {
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed < MIN_SPEED) speed = MIN_SPEED;
    return speed;
}

int32_t Movement::getLeftMotorSpeed() {
    return clampSpeed(leftMotorSpeed);
}

int32_t Movement::getRightMotorSpeed() {
    return clampSpeed(rightMotorSpeed);
}
