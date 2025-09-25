#ifndef WEIGHT_DETECTION_H
#define WEIGHT_DETECTION_H

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "navigation.hpp"
#include "debug.hpp"

// ====== Detection Thresholds ======

#define WEIGHT_DETECTION_THRESHOLD 150   // Min difference to confirm weight
#define DETECTION_TIMEOUT   2000   // Allowable variance for position check

// ====== WeightDetection Class ======
// Handles logic for detecting weights using TOF sensors
class WeightDetection {
private:
    // ---- Difference Measurements ----
    int32_t frontLeftDifference;
    int32_t frontRightDifference;
    int32_t sideRightDifference;
    int32_t sideLeftDifference;

    // ---- Sensor Detection Flags ----
    bool detectingSensors[TARGET_SENSOR_COUNT];
    uint64_t lastDetectTimeFront = 0;
    uint64_t lastDetectTimeSide = 0;

public:
    // ---- Main Update Function ----
    void updateWeightDetection();

    // ---- Detection Checks ----
    bool weightDetectedFront();           // Check front-facing sensors
    bool weightDetectedSide();            // Check side-facing sensors
    int32_t getTargetDifference(bool leftSide);  // Get difference per side
    void markDetectionFront(); 
    void markDetectionSide();             // Mark detection time
    bool detectionTimeoutFront();       // Check if any sensor is detecting
    bool detectionTimeoutSide();


    // ---- Accessor ----
    bool getDetectingSensor(int index);   // Return flag from detectingSensors[]
};

// ====== Global Instance ======
extern WeightDetection weightDetector;

#endif  // WEIGHT_DETECTION_H
