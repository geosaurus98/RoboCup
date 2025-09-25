#ifndef CONTROLLER_H 
#define CONTROLLER_H  

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "fsm.hpp"
#include "navigation.hpp"
#include "debug.hpp"

// ====== Enums ======
enum class turnDirection {
    left,
    right,
    forward
};

// ====== Controller Class ======
class Controller {
private:
    // ---- Constants ----
    #define ALPHA 0.2                         // Smoothing factor
    #define INVERT_THRESHOLD 150              // Threshold for flipping error direction
    #define CLEAR_DISTANCE_THRESHOLD 800      // Distance considered as "clear"
    #define TURN_TOLERANCE 120

    #define WEIGHT_DETECTION_SCALER 8         // Weight influence on error
    #define HEADING_SCALER 300                // Heading correction scale

    // ---- Sensor Weights (L0, L1, R0, R1) ----
    int weights[DISTANCE_SENSOR_COUNT] = {3, 1, 2, 2, 1, 3};  

    // ---- Tuning Parameters ----
    //const float Kp = 0.02;                   // Proportional gain
    const float Kp = 0.018; 

    // ---- Internal State ----
    int32_t error;
    int32_t smoothedError = 0;
    int32_t proximity;
    int32_t output;
    int32_t leftSideError;
    int32_t rightSideError;
    turnDirection currentTurnDirection = turnDirection::right;
    bool rotating = false;

public:
    // ---- Main Update Loop ----
    void update();

    // ---- Core Calculations ----
    int32_t calculateProximity(int index);
    void calculateOutput();
    void calculateError();
    void calculateSmoothedError();
    void calculateTurnDirection();

    // ---- Accessors ----
    int32_t getPickupWeightError();
    int32_t getWallProximityError();
    int32_t getHeadingError();
    int32_t getOutput();
    int32_t getError();
    int32_t getSmoothedError();
    int32_t getWallError();
    turnDirection getTurnDirection();
};

// ====== Global Controller Instance ======
extern Controller controller;

// ====== External Update Function ======
void controllerUpdate();

#endif  // CONTROLLER_H
