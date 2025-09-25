#include "weightDetection.hpp"

// ====== Global Instance ======
WeightDetection weightDetector;

// ====== Update Sensor Differences and Detection Flags ======
void WeightDetection::updateWeightDetection() {
    // Calculate differences from paired TOF and ultrasound sensors
    sideLeftDifference   = sensors.getTargetSensor(1) - sensors.getTargetSensor(0);
    frontLeftDifference  = sensors.getTargetSensor(3) - sensors.getTargetSensor(2);
    frontRightDifference = sensors.getTargetSensor(5) - sensors.getTargetSensor(4);
    sideRightDifference  = sensors.getTargetSensor(7) - sensors.getTargetSensor(6);
    

    int32_t differences[TARGET_SENSOR_COUNT/2] = {
        sideLeftDifference,
        frontLeftDifference,
        frontRightDifference,
        sideRightDifference
    };

    // Update detecting flags based on thresholds
    for (int i = 0; i < TARGET_SENSOR_COUNT/2; ++i) {
        detectingSensors[i] = differences[i] > WEIGHT_DETECTION_THRESHOLD;
    }


}

// ====== Check if a Side Weight is Detected ======
bool WeightDetection::weightDetectedSide() {
    return (detectingSensors[0] || detectingSensors[3]);
    //return false;
}

// ====== Check if a Front Weight is Detected ======
bool WeightDetection::weightDetectedFront() {
    return (detectingSensors[1] || detectingSensors[2]);  
    //return false;
}


// ====== Access Individual Sensor Detection Status ======
bool WeightDetection::getDetectingSensor(int index) {
    return detectingSensors[index];
}

// ====== Return Absolute Target Difference for Left or Right ======
int32_t WeightDetection::getTargetDifference(bool leftSide) {
    return leftSide ? abs(frontLeftDifference) : abs(frontRightDifference);
}


// Checks if detection has occurred within the last 2 seconds
bool WeightDetection::detectionTimeoutFront() {
    if (weightDetectedFront()) {
        lastDetectTimeFront = millis();
    }
    uint64_t currentTime = millis();
    return (currentTime - lastDetectTimeFront) > DETECTION_TIMEOUT;
}

// Checks if detection has occurred within the last 2 seconds
bool WeightDetection::detectionTimeoutSide() {
    if (weightDetectedSide()) {
        lastDetectTimeSide = millis();
    }
    uint64_t currentTime = millis();
    return (currentTime - lastDetectTimeSide) > DETECTION_TIMEOUT;
}