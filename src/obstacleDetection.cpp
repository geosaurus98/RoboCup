#include "obstacleDetection.hpp"

// ====== Global Instance ======
ObstacleDetection obstacleDetector;

// ====== Collision Detection ======
// Returns true if either front switch is triggered
bool ObstacleDetection::collisionDetected() {
    //return sensors.getSwitch(0) || sensors.getSwitch(1);
    return false;
}

// ====== Close-Proximity Wall Detection ======
// Returns true if any distance sensor reports a value below safe minimum
bool ObstacleDetection::wallTooClose() {
    return (sensors.getDistanceSensor(1) < FRONT_MIN_WALL_DISTANCE) || 
           (sensors.getDistanceSensor(2) < FRONT_MIN_WALL_DISTANCE) ||
           (sensors.getDistanceSensor(0) < SIDE_MIN_WALL_DISTANCE) || 
           (sensors.getDistanceSensor(3) < SIDE_MIN_WALL_DISTANCE);
}

// ====== General Wall Detection in Path ======
// Returns true if any wall is within the defined detection range
bool ObstacleDetection::wallInPath() {
    return (sensors.getDistanceSensor(1) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(2) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(0) < SIDE_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(3) < SIDE_RANGING_THRESHOLD);
}
