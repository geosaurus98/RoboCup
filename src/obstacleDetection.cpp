#include "obstacleDetection.hpp"

// ====== Global Instance ======
ObstacleDetection obstacleDetector;

// ====== Collision Detection ======
// Returns true if either front switch is triggered
bool ObstacleDetection::collisionDetected() {
    //return sensors.getSwitch(0) || sensors.getSwitch(1);
    // return (sensors.getDistanceSensor(0) < COLLISION) ||
    //     (sensors.getDistanceSensor(1) < COLLISION) || 
    //     (sensors.getDistanceSensor(2) < COLLISION) ||
    //     (sensors.getDistanceSensor(3) < COLLISION) || 
    //     (sensors.getDistanceSensor(4) < COLLISION) ||
    //     (sensors.getDistanceSensor(5) < COLLISION) || 
    //     (sensors.getTargetSensor(3) < COLLISION) ||  
    //     (sensors.getTargetSensor(5) < COLLISION);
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
    // Use more restrictive thresholds for path blocking - only block when closer
    return (sensors.getDistanceSensor(2) < 450) ||  // Old: FRONT_RANGING_THRESHOLD (700)
           (sensors.getDistanceSensor(3) < 450) ||  // Old: FRONT_RANGING_THRESHOLD (700)
           (sensors.getDistanceSensor(1) < 350) ||  // Old: FRONT_SIDE_RANGING_THRESHOLD (600)
           (sensors.getDistanceSensor(4) < 350) ||  // Old: FRONT_SIDE_RANGING_THRESHOLD (600)
           (sensors.getDistanceSensor(0) < 300) ||  // Old: SIDE_RANGING_THRESHOLD (450)
           (sensors.getDistanceSensor(5) < 300);    // Old: SIDE_RANGING_THRESHOLD (450)
    
    /* Original implementation:
    return (sensors.getDistanceSensor(2) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(3) < FRONT_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(1) < FRONT_SIDE_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(4) < FRONT_SIDE_RANGING_THRESHOLD) || 
           (sensors.getDistanceSensor(0) < SIDE_RANGING_THRESHOLD) ||
           (sensors.getDistanceSensor(5) < SIDE_RANGING_THRESHOLD);
    */
}

bool ObstacleDetection::inCorridor() {
    if (sensors.getDistanceSensor(2) > FRONT_MIN_WALL_DISTANCE && sensors.getDistanceSensor(3) > FRONT_MIN_WALL_DISTANCE) {
        if ((sensors.getDistanceSensor(0) < 700 && sensors.getDistanceSensor(5) < 700) || (sensors.getDistanceSensor(1) < 400 && sensors.getDistanceSensor(4) < 400)) {
            return true;
        }
    } 
    return false;
}


bool ObstacleDetection::wallToRear() {
    return sensors.getRearSensor() < 150;
}

int ObstacleDetection::rearDistance() {
    return sensors.getRearSensor();
}

bool ObstacleDetection::rampFound() {
    return (sensors.getTargetSensor(3) < RAMP_SET_POINT && sensors.getTargetSensor(2) < RAMP_SET_POINT) ||
            (sensors.getTargetSensor(4) < RAMP_SET_POINT && sensors.getTargetSensor(5) < RAMP_SET_POINT);
}

bool ObstacleDetection::stuckAtBase() {
    return (sensors.getDistanceSensor(1) < 90 || sensors.getDistanceSensor(4) < 90);
}