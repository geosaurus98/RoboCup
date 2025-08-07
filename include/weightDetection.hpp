#ifndef WEIGHT_DETECTION_H
#define WEIGHT_DETECTION_H

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "navigation.hpp"
#include "debug.hpp"

// ====== Detection Thresholds ======
#define WEIGHT_DETECTION_THRESHOLD 150   // Min difference to confirm weight
#define WEIGHT_POSITION_THRESHOLD   20   // Allowable variance for position check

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
    bool detectingSensors[SENSOR_COUNT];

public:
    // ---- Main Update Function ----
    void updateWeightDetection();

    // ---- Detection Checks ----
    bool weightDetectedFront();           // Check front-facing sensors
    bool weightDetectedSide();            // Check side-facing sensors
    int32_t getTargetDifference(bool leftSide);  // Get difference per side

    // ---- Accessor ----
    bool getDetectingSensor(int index);   // Return flag from detectingSensors[]
};

// ====== Global Instance ======
extern WeightDetection weightDetector;

#endif  // WEIGHT_DETECTION_H
