#ifndef WEIGHT_DETECTION_H
#define WEIGHT_DETECTION_H

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "navigation.hpp"
#include "debug.hpp"

// ====== Detection Thresholds ======

#define WEIGHT_DETECTION_THRESHOLD 150   // Min difference to confirm weight
#define DETECTION_TIMEOUT   2000   // Allowable variance for position check
#define MIN_DETECTION_DURATION 100      // Minimum time (ms) to confirm detection (side sensors use 30ms)
#define MAX_SENSOR_SYNC_DELAY 80        // Maximum allowed delay between sensors (160ms for side sensors)
#define GRADIENT_THRESHOLD 25           // Max change rate (mm/cycle) for stable wall (37.5mm for side sensors)
#define OBJECT_MIN_DIFFERENCE 100       // Minimum difference for object vs wall noise (side sensors use 40mm)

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
    
    // ---- Temporal Consistency Tracking ----
    uint64_t detectionStartTime[TARGET_SENSOR_COUNT/2];  // When each pair started detecting
    bool stableDetection[TARGET_SENSOR_COUNT/2];         // Confirmed stable detection
    bool lastDetectionState[TARGET_SENSOR_COUNT/2];      // Previous detection state
    
    // ---- Sensor Synchronization ----
    uint64_t sensorLastChangeTime[TARGET_SENSOR_COUNT];  // Last time each sensor changed significantly
    
    // ---- Gradient Detection ----
    int32_t previousDifferences[TARGET_SENSOR_COUNT/2];  // Previous cycle differences
    bool gradientInitialized = false;

public:
    // ---- Main Update Function ----
    void updateWeightDetection();
    
    // ---- Helper Functions ----
    bool areSensorsSynchronized(int topSensorIdx, int bottomSensorIdx);
    bool isStableDetection(int sensorPairIdx);
    bool isGradualWallApproach(int sensorPairIdx, int32_t currentDifference);
    float calculateDetectionConfidence(int sensorPairIdx);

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
