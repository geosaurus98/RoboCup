#ifndef FSM_H 
#define FSM_H  

// ====== Include Dependencies ======
#include "debug.hpp"
#include "weightDetection.hpp"
#include "obstacleDetection.hpp"
#include "homing.hpp"
#include "failSafe.hpp"
#include "navigation.hpp"
static bool sabotageCaleb = true;

// ====== Enumerated States ======

// Movement control states
enum class driveState {
    Normal,
    Rotate,
    Forward,
    Reverse,
    Stop,
    TurnLeft,   // Direct left turn for weight detection
    TurnRight,   // Direct right turn for weight detection
    SlowReverse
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
    bool inAvoidanceMode = false;        // Flag to track if we're actively avoiding walls
    unsigned long lastWallAvoidTime = 0; // Last time we had to avoid a wall
    #define MAX_WEIGHTS 3
    #define WALL_CLEAR_TIMEOUT 800       // Time to wait after wall avoidance before trying gotoHeading again (reduced from 2000)

public:
    void updateGoalState();
    goalState getCurrentGoalState();
    void sabotage();
    void resetAvoidanceMode();  // Reset wall avoidance state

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
            case detectionState::homeBase:           return "At Base";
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
    #define SIDE_TURN_DURATION 1100         // Maximum duration for side weight turns
    #define SIDE_TURN_ANGLE 90              // Target turn angle for side weight detection
    #define SIDE_TURN_TIMEOUT 2000          // Maximum time to wait for turn completion
    unsigned long reverseStartTime;         // Timestamp for reverse start
    unsigned long randomiseStartTime;
    unsigned long sideTurnStartTime;        // Timestamp for side turns
    int sideTurnTargetHeading;              // Target heading for side turn
    bool reversing = false;                 // Flag for reversing state
    bool randomising = false;
    bool randomise = false;
    bool turningToSide = false;             // Flag for side turning state
    

    driveState currentDriveState = driveState::Normal;

public:
    void updateDriveState();
    driveState getCurrentDriveState();
    bool randomiseMovement();
    void resetSideTurning();  // Helper to reset side turning state

    const char* driveStateToString(driveState currentDriveState) {
        switch (currentDriveState) {
            case driveState::Normal:    return "Normal";
            case driveState::Rotate:    return "Rotate";
            case driveState::Reverse:   return "Reverse";
            case driveState::Forward:   return "Forward";
            case driveState::TurnLeft:  return "TurnLeft";
            case driveState::TurnRight: return "TurnRight";
            case driveState::Stop:      return "Stop";
            case driveState::SlowReverse: return "SlowReverse";
            default:                    return "Unknown";
        }
    }
};

extern DriveStateController driveStateController;

// ====== FSM Task Runner ======
void stateTask();

#endif  // FSM_H
