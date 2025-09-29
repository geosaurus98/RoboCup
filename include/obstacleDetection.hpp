#ifndef OBSTACLE_DETECTION_H
#define OBSTACLE_DETECTION_H

// ====== Include Dependencies ======
#include "sensors.hpp"

// ====== ObstacleDetection Class ======
// Handles detection of collisions and walls using sensor data
class ObstacleDetection {
private:
    // ---- Distance Thresholds (in mm) ----
    #define FRONT_RANGING_THRESHOLD    700  // Max range for detecting frontal walls
    #define FRONT_SIDE_RANGING_THRESHOLD     600  // Max range for detecting side walls
    #define SIDE_RANGING_THRESHOLD 450
    //#define FRONT_MIN_WALL_DISTANCE    240   // Too close front wall threshold
    #define FRONT_MIN_WALL_DISTANCE    280   // Too close front wall threshold
    #define FRONT_SIDE_MIN_WALL_DISTANCE     190   // Too close side wall threshold
    #define SIDE_MIN_WALL_DISTANCE  430   

    #define RAMP_SET_POINT 100

    #define COLLISION  90   

public:
    // ---- Detection Methods ----
    bool collisionDetected();   // Returns true if wall is very close in front or sides
    bool wallInPath();          // Returns true if wall is present but not yet critical
    bool wallTooClose();        // Returns true if wall proximity is unsafe
    bool inCorridor();         // Returns true if robot is in a corridor-like space
    bool wallToRear();
    int rearDistance(); // Returns rear sensor distance in mm
    bool rampFound();
    bool stuckAtBase();

    // Safe gate opening distance (in mm)
    static constexpr int SAFE_GATE_DISTANCE = 50;
};

// ====== Global Obstacle Detector Instance ======
extern ObstacleDetection obstacleDetector;

#endif  // OBSTACLE_DETECTION_H
