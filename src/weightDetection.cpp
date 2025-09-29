#include "weightDetection.hpp"

// ====== Global Instance ======
WeightDetection weightDetector;

// ====== Update Sensor Differences and Detection Flags ======
void WeightDetection::updateWeightDetection() {
    unsigned long currentTime = millis();
    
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

    // Track individual sensor changes for synchronization checking
    int32_t currentSensorValues[TARGET_SENSOR_COUNT] = {
        sensors.getTargetSensor(0), sensors.getTargetSensor(1),
        sensors.getTargetSensor(2), sensors.getTargetSensor(3),
        sensors.getTargetSensor(4), sensors.getTargetSensor(5),
        sensors.getTargetSensor(6), sensors.getTargetSensor(7)
    };
    
    static int32_t previousSensorValues[TARGET_SENSOR_COUNT] = {0};
    static bool initialized = false;
    
    if (!initialized) {
        for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
            previousSensorValues[i] = currentSensorValues[i];
            sensorLastChangeTime[i] = currentTime;
        }
        initialized = true;
    }
    
    // Update sensor change timestamps
    for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
        // More sensitive change detection for side sensors (indices 0,1 and 6,7)
        int changeThreshold = ((i == 0 || i == 1 || i == 6 || i == 7) ? 25 : 50);  // 25mm for side sensors, 50mm for front
        
        if (abs(currentSensorValues[i] - previousSensorValues[i]) > changeThreshold) {
            sensorLastChangeTime[i] = currentTime;
            previousSensorValues[i] = currentSensorValues[i];
        }
    }

    // Initialize gradient tracking
    if (!gradientInitialized) {
        for (int i = 0; i < TARGET_SENSOR_COUNT/2; i++) {
            previousDifferences[i] = differences[i];
        }
        gradientInitialized = true;
    }

    // Update detecting flags - different logic for side vs front sensors
    for (int i = 0; i < TARGET_SENSOR_COUNT/2; ++i) {
        bool rawDetection = differences[i] > WEIGHT_DETECTION_THRESHOLD;
        
        // Front sensors (indices 1 and 2) use simple old implementation
        if (i == 1 || i == 2) {
            detectingSensors[i] = rawDetection;
        }
        // Side sensors (indices 0 and 3) use enhanced filtering with higher sensitivity
        else if (i == 0 || i == 3) {
            bool isGradualApproach = isGradualWallApproach(i, differences[i]);
            bool hasMinDifference = differences[i] > (OBJECT_MIN_DIFFERENCE * 0.4); // Much more sensitive: 40mm instead of 100mm
            
            // Enhanced detection criteria for side sensors - more lenient
            bool validDetection = rawDetection && !isGradualApproach && hasMinDifference;
            
            // Check if this is a new detection or continuation
            if (validDetection && !lastDetectionState[i]) {
                // New detection started
                detectionStartTime[i] = currentTime;
                stableDetection[i] = false;
            } else if (!validDetection && lastDetectionState[i]) {
                // Detection ended
                stableDetection[i] = false;
            } else if (validDetection && lastDetectionState[i]) {
                // Continuing detection - much faster response for brief flashes
                bool hasStableTime = (currentTime - detectionStartTime[i]) >= (MIN_DETECTION_DURATION * 0.3); // Very fast: 30ms instead of 100ms
                // Relax synchronization requirement for brief detections
                bool areSynced = areSensorsSynchronized(i*2, i*2 + 1) || (currentTime - detectionStartTime[i]) < 50;  // Allow async for first 50ms
                
                if (hasStableTime && areSynced) {
                    stableDetection[i] = true;
                }
            }
            
            lastDetectionState[i] = validDetection;
            detectingSensors[i] = stableDetection[i];
        }
        
        // Update previous difference for next gradient calculation
        previousDifferences[i] = differences[i];
    }
}

// ====== Check if a Side Weight is Detected ======
bool WeightDetection::weightDetectedSide() {
    //return (detectingSensors[0] || detectingSensors[3]);
    return false;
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

// ====== Helper Functions ======
bool WeightDetection::areSensorsSynchronized(int topSensorIdx, int bottomSensorIdx) {
    unsigned long currentTime = millis();
    unsigned long topLastChange = sensorLastChangeTime[topSensorIdx];
    unsigned long bottomLastChange = sensorLastChangeTime[bottomSensorIdx];
    
    // Check if this is a side sensor pair (indices 0-1 or 6-7)
    bool isSideSensor = (topSensorIdx == 0 || topSensorIdx == 6);
    int syncDelay = isSideSensor ? (MAX_SENSOR_SYNC_DELAY * 2) : MAX_SENSOR_SYNC_DELAY; // 160ms for side sensors
    
    // Both sensors should have changed recently and within sync window of each other
    bool bothRecentlyChanged = (currentTime - topLastChange) < syncDelay && 
                              (currentTime - bottomLastChange) < syncDelay;
    
    bool changeTimesClose = abs((long)(topLastChange - bottomLastChange)) < syncDelay;
    
    return bothRecentlyChanged || changeTimesClose;
}

bool WeightDetection::isStableDetection(int sensorPairIdx) {
    return stableDetection[sensorPairIdx];
}

bool WeightDetection::isGradualWallApproach(int sensorPairIdx, int32_t currentDifference) {
    if (!gradientInitialized) {
        return false;  // Can't determine gradient on first reading
    }
    
    int32_t gradient = currentDifference - previousDifferences[sensorPairIdx];
    
    // Use more sensitive gradient threshold for side sensors (indices 0 and 3)
    int32_t threshold = GRADIENT_THRESHOLD;
    if (sensorPairIdx == 0 || sensorPairIdx == 3) {
        threshold = GRADIENT_THRESHOLD * 1.5;  // 37.5mm instead of 25mm for side sensors - more lenient
    }
    
    // If the difference is increasing gradually, it's likely a wall approach
    // Objects typically cause sudden, significant differences
    return (gradient > 0 && gradient < threshold);
}

float WeightDetection::calculateDetectionConfidence(int sensorPairIdx) {
    if (!stableDetection[sensorPairIdx]) {
        return 0.0f;
    }
    
    unsigned long currentTime = millis();
    float confidence = 0.0f;
    
    // Time stability factor (0.0 to 0.4)
    unsigned long detectionDuration = currentTime - detectionStartTime[sensorPairIdx];
    float timeScore = min(0.4f, detectionDuration / (float)MIN_DETECTION_DURATION * 0.4f);
    
    // Synchronization factor (0.0 to 0.3)
    bool synced = areSensorsSynchronized(sensorPairIdx*2, sensorPairIdx*2 + 1);
    float syncScore = synced ? 0.3f : 0.0f;
    
    // Difference magnitude factor (0.0 to 0.3)
    int32_t differences[4] = {sideLeftDifference, frontLeftDifference, frontRightDifference, sideRightDifference};
    float diffScore = min(0.3f, (differences[sensorPairIdx] - WEIGHT_DETECTION_THRESHOLD) / (float)WEIGHT_DETECTION_THRESHOLD * 0.3f);
    
    confidence = timeScore + syncScore + diffScore;
    return min(1.0f, confidence);
}