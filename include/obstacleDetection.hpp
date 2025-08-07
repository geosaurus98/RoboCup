#ifndef OBSTACLE_DETECTION_H
#define OBSTACLE_DETECTION_H

// ====== Include Dependencies ======
#include "sensors.hpp"

// ====== ObstacleDetection Class ======
// Handles detection of collisions and walls using sensor data
class ObstacleDetection {
private:
    // ---- Distance Thresholds (in mm) ----
    #define FRONT_RANGING_THRESHOLD    1000  // Max range for detecting frontal walls
    #define SIDE_RANGING_THRESHOLD     1000  // Max range for detecting side walls
    #define FRONT_MIN_WALL_DISTANCE    240   // Too close front wall threshold
    #define SIDE_MIN_WALL_DISTANCE     190   // Too close side wall threshold

public:
    // ---- Detection Methods ----
    bool collisionDetected();   // Returns true if wall is very close in front or sides
    bool wallInPath();          // Returns true if wall is present but not yet critical
    bool wallTooClose();        // Returns true if wall proximity is unsafe
};

// ====== Global Obstacle Detector Instance ======
extern ObstacleDetection obstacleDetector;

#endif  // OBSTACLE_DETECTION_H
