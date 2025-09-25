#ifndef FSM_H 
#define FSM_H  

// ====== Include Dependencies ======
#include "debug.hpp"
#include "weightDetection.hpp"
#include "obstacleDetection.hpp"
#include "homing.hpp"
#include "failSafe.hpp"

// ====== Enumerated States ======

// Movement control states
enum class driveState {
    Normal,
    Rotate,
    Forward,
    Reverse,
    Stop
};

// Sensor-based detection states
enum class detectionState {
    scanning,
    wallClose,
    weightDetectedFront,
    weightDetectedSide,
    collision,
    homeBase
};

// Goal-oriented behavior states
enum class goalState {
    pickupWeight,
    gotoHeading,
    avoidWall
};

enum class harvesterState {
    free,
    stuck,
    reallyStuck
};

extern harvesterState harvesterCondition;


// Adding in at base state for when isBaseColour is true
// Probably want to rotate robot to face far corner so that weights can be deposited and then robot can drive off

// ====== Goal State Controller ======
// Determines high-level robot intent (e.g., fetch, rotate, avoid)
class GoalStateController {
private:
    goalState currentGoalState = goalState::avoidWall;
    bool returningHome = false;
    #define MAX_WEIGHTS 3

public:
    void updateGoalState();
    goalState getCurrentGoalState();
    void handleReturnHome();

    const char* goalStateToString(goalState currentGoalState) {
        switch (currentGoalState) {
            case goalState::pickupWeight: return "pickupWeight";
            case goalState::gotoHeading:  return "gotoHeading";
            case goalState::avoidWall:    return "avoidWall";
            default:                      return "Unknown";
        }
    }
};

extern GoalStateController goalStateController;

// ====== Detection State Controller ======
// Determines what the sensors are currently detecting
class DetectionStateController { 
private:
    detectionState currentDetectionState = detectionState::scanning;
    

public:
    void updateDetectionState();
    detectionState getCurrentDetectionState(); 

    const char* detectionStateToString(detectionState currentDetectionState) {
        switch (currentDetectionState) {
            case detectionState::weightDetectedFront: return "Detected Front";
            case detectionState::weightDetectedSide:  return "Detected Side";
            case detectionState::scanning:            return "Scanning";
            case detectionState::wallClose:           return "WallClose";
            case detectionState::collision:           return "Collision";
            default:                                  return "Unknown";
        }
    }
};

extern DetectionStateController detectionStateController;

// ====== Drive State Controller ======
// Determines how the robot is physically moving
class DriveStateController {
private:
    #define REVERSE_DURATION 700           // Duration to reverse after a collision
    #define TURN_DURATION 3000 
    unsigned long reverseStartTime;         // Timestamp for reverse start
    unsigned long randomiseStartTime;
    bool reversing = false;                 // Flag for reversing state
    bool randomising = false;
    bool randomise = false;
    

    driveState currentDriveState = driveState::Normal;

public:
    void updateDriveState();
    driveState getCurrentDriveState();
    bool randomiseMovement();

    const char* driveStateToString(driveState currentDriveState) {
        switch (currentDriveState) {
            case driveState::Normal:  return "Normal";
            case driveState::Rotate:  return "Rotate";
            case driveState::Reverse: return "Reverse";
            case driveState::Forward: return "Forward";
            default:                  return "Unknown";
        }
    }
};

extern DriveStateController driveStateController;

// ====== FSM Task Runner ======
void stateTask();

#endif  // FSM_H