#ifndef MOVEMENT_H 
#define MOVEMENT_H  

// ====== Include Dependencies ======
#include <Servo.h>
#include "controller.hpp"
#include "fsm.hpp"

// ====== Movement Class Declaration ======
// Handles driving, harvesting, gate and servo control
class Movement {
private:
    // ---- Motor Speeds (PWM values) ----
    #define STATIONARY         1500
    #define BASE_SPEED_FORWARD 1900
    #define BASE_SPEED_REVERSE 1100
    #define MIN_SPEED          1020
    #define MAX_SPEED          1980
    #define HARVESTER_SPEED    1100
    #define SERVO_SPEED        1100

    // ---- Servo Reset Angles ----
    #define LEFT_SERVO_RESET   35
    #define RIGHT_SERVO_RESET  135

    // ---- Servo Instances ----
    Servo leftMotor;
    Servo rightMotor;
    Servo harvester;
    Servo leftServo;
    Servo rightServo;
    Servo gateServo;
    Servo smallServo;

    // ---- Pin Assignments ----
    int leftPin        = 0;
    int rightPin       = 1;
    int harvesterPin   = 8;
    int leftServoPin   = 21;
    int rightServoPin  = 15;
    int gateServoPin   = 20;
    int smallServoPin  = 14;

    // ---- Stored PWM Values ----
    int32_t leftMotorSpeed;
    int32_t rightMotorSpeed;

public:
    // ---- Initialization ----
    void setup();

    // ---- Servo Control ----
    void rightServoMove(int angle);   
    void leftServoMove(int angle);

    // ---- Gate Control ----
    void openGate();
    void closeGate();

    // ---- Motor Control ----
    void driveMotors();
    void harvesterMotor();

    // ---- Utility ----
    int32_t clampSpeed(int32_t speed);
    int32_t getRightMotorSpeed();
    int32_t getLeftMotorSpeed();
};

// ====== Global Movement Instance ======
extern Movement movement;

// ====== Main Movement Task ======
void movementTask(void);

#endif  // MOVEMENT_H
