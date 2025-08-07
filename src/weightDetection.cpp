#include "weightDetection.hpp"

// ====== Global Instance ======
WeightDetection weightDetector;

// ====== Update Sensor Differences and Detection Flags ======
void WeightDetection::updateWeightDetection() {
    // Calculate differences from paired TOF and ultrasound sensors
    frontLeftDifference  = sensors.getTargetSensor(0) - sensors.getTargetSensor(1);
    frontRightDifference = sensors.getTargetSensor(2) - sensors.getTargetSensor(3);
    sideRightDifference  = sensors.getUltrasoundSensor(0) - sensors.getUltrasoundSensor(1);
    sideLeftDifference   = sensors.getUltrasoundSensor(2) - sensors.getUltrasoundSensor(3);

    // Update detecting flags based on thresholds
    detectingSensors[0] = (abs(sideRightDifference)  > WEIGHT_DETECTION_THRESHOLD);  // Right side
    detectingSensors[3] = (abs(sideLeftDifference)   > WEIGHT_DETECTION_THRESHOLD);  // Left side
    detectingSensors[2] = (abs(frontLeftDifference)  > WEIGHT_DETECTION_THRESHOLD);  // Front-left
    detectingSensors[1] = (abs(frontRightDifference) > WEIGHT_DETECTION_THRESHOLD);  // Front-right
}

// ====== Check if a Side Weight is Detected ======
bool WeightDetection::weightDetectedSide() {
    return detectingSensors[0] || detectingSensors[3];
}

// ====== Check if a Front Weight is Detected ======
bool WeightDetection::weightDetectedFront() {
    return detectingSensors[1] || detectingSensors[2];
}

// ====== Access Individual Sensor Detection Status ======
bool WeightDetection::getDetectingSensor(int index) {
    return detectingSensors[index];
}

// ====== Return Absolute Target Difference for Left or Right ======
int32_t WeightDetection::getTargetDifference(bool leftSide) {
    return leftSide ? abs(frontLeftDifference) : abs(frontRightDifference);
}
