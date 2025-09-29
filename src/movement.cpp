#include "movement.hpp"

// ====== Global Movement Instance ======
Movement movement;
harvesterState harvesterCondtion;
static bool stopMovement = false;
// ====== Movement Task ======
// Call this periodically to update movement-related components
void movementTask() {
    controller.update();
    if (!stopMovement) {
        movement.driveMotors();
        movement.harvesterMotor();
    } else {
        movement.stopMotors();
    }
    
    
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
    closeGate(); 

}

void Movement::stopMotors() {
    stopMovement = true;
    leftMotor.writeMicroseconds(STATIONARY);
    rightMotor.writeMicroseconds(STATIONARY);
    harvester.writeMicroseconds(STATIONARY);
}

void Movement::startMotors() {
    stopMovement = false;
}

// ====== Main Drive Motor Control ======
void Movement::driveMotors() {
    // Skip motor control if currently wiggling during dump
    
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
        case driveState::SlowReverse:
            leftMotorSpeed  = BASE_SPEED_REVERSE + 250;  
            rightMotorSpeed = BASE_SPEED_REVERSE + 250;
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
        } else if (elapsed >= 6000) {
            reversing = true;
            harvesterCondition = harvesterState::reallyStuck;
        }
        else if (elapsed >= 3000) {
            reversing = true;
            harvesterCondition = harvesterState::stuck;
            // Reverse harvester for 1.5 seconds when stuck
            unsigned long jamStart = millis();
            while (millis() - jamStart < 1000) {
                harvester.writeMicroseconds(REVERSE_HARVESTER_SPEED);
            }
            harvester.writeMicroseconds(HARVESTER_SPEED);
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
