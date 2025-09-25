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
    if (!inCorridor()) {
        return (sensors.getDistanceSensor(0) < SIDE_MIN_WALL_DISTANCE) ||
            (sensors.getDistanceSensor(1) < FRONT_SIDE_MIN_WALL_DISTANCE) || 
            (sensors.getDistanceSensor(2) < FRONT_MIN_WALL_DISTANCE) ||
            (sensors.getDistanceSensor(3) < FRONT_MIN_WALL_DISTANCE) || 
            (sensors.getDistanceSensor(4) < FRONT_SIDE_MIN_WALL_DISTANCE) ||
            (sensors.getDistanceSensor(5) < SIDE_MIN_WALL_DISTANCE);
    } 
    return false;
}

// ====== General Wall Detection in Path ======
// Returns true if any wall is within the defined detection range
bool ObstacleDetection::wallInPath() {
    return (sensors.getDistanceSensor(2) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(3) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(1) < FRONT_SIDE_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(4) < FRONT_SIDE_RANGING_THRESHOLD) || 
           (sensors.getDistanceSensor(0) < SIDE_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(5) < SIDE_RANGING_THRESHOLD);
}

bool ObstacleDetection::inCorridor() {
    if (sensors.getDistanceSensor(2) > FRONT_MIN_WALL_DISTANCE && sensors.getDistanceSensor(3) > FRONT_MIN_WALL_DISTANCE) {
        if ((sensors.getDistanceSensor(0) < 700 && sensors.getDistanceSensor(5) < 700) || (sensors.getDistanceSensor(1) < 400 && sensors.getDistanceSensor(4) < 400)) {
            return true;
        }
    } 
    return false;
}

