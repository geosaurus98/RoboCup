#include "sensors.hpp"
#include "bluetooth.hpp"

// ====== Global Sensors Instance ======
Sensors sensors;

// ====== Periodic Sensor Task ======
void sensorTask() {
 
    sensors.readTOFL1();
    sensors.readTOFL0();
    
    sensors.readIR(); 
    sensors.readSwitch();
    sensors.readUltrasounds();
    sensors.readInductive();
    sensors.updateDistanceSensors();
    sensors.updateTargetSensors();
    sensors.updateIMU();
    //sensors.checkTimeout();
    sensors.filterReadings();
    sensors.readRearTOF();
    sensors.checkTOFSetupTimer();  // Check if TOF setup should be run
    bluetooth_task();  
    //tone(SPEAKER_PIN, 40000);
}

// ====== Setup & Initialization ======
void Sensors::setupTOF() {
    
    //debug.yellowLed();
    io.begin(SX1509_ADDRESS);
    
    
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.pinMode(xshutPinsL0[i], OUTPUT);
        io.digitalWrite(xshutPinsL0[i], LOW);
        io.pinMode(xshutPinsL1[i], OUTPUT);
        io.digitalWrite(xshutPinsL1[i], LOW);
    }

    // Initialize VL53L0X sensors
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.digitalWrite(xshutPinsL0[i], HIGH);
        delay(2);
        sensorsL0[i] = VL53L0X();
        sensorsL0[i].setTimeout(500);
        if (!sensorsL0[i].init()) {
            Serial.print("Failed to detect and initialize sensor L0 ");
            Serial.println(i);
            //while (1);
        }
        sensorsL0[i].setMeasurementTimingBudget(50000);
        sensorsL0[i].setAddress(VL53L0X_ADDRESS_START + i);
        sensorsL0[i].startContinuous(50);
    }

    // Initialize VL53L1X sensors
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.digitalWrite(xshutPinsL1[i], HIGH);
        delay(2);
        sensorsL1[i] = VL53L1X();
        sensorsL1[i].setTimeout(500);
        if (!sensorsL1[i].init()) {
            Serial.print("Failed to detect and initialize sensor L1 ");
            Serial.println(i);
            //while (1);
        }
        sensorsL1[i].setAddress(VL53L1X_ADDRESS_START + i);
        sensorsL1[i].setDistanceMode(VL53L1X::Medium);
        sensorsL1[i].setMeasurementTimingBudget(50000);
        sensorsL1[i].setROICenter(199);
        sensorsL1[i].setROISize(16, 4);
        sensorsL1[i].startContinuous(50);
    }

    //Rear Sensor 
    io.pinMode(xshutPinsL0[4], OUTPUT);
    io.digitalWrite(xshutPinsL0[4], LOW);

    io.digitalWrite(xshutPinsL0[4], HIGH);
    delay(10);
    sensorsL0[4] = VL53L0X();
    sensorsL0[4].setTimeout(500);
    if (!sensorsL0[4].init()) {
        Serial.print("Failed to detect and initialize sensor L0 ");
        Serial.println(4);
        //while (1);
    }
    sensorsL0[4].setMeasurementTimingBudget(50000);
    sensorsL0[4].setAddress(VL53L0X_ADDRESS_START + 4);
    sensorsL0[4].startContinuous(50);

    
    io.begin(0x3E);  
    io.pinMode(SX1509_AIO3, INPUT);
    io.pinMode(SX1509_AIO6, INPUT);
    io.pinMode(SX1509_AIO5, INPUT);
}


void Sensors::setup() {
    Wire.begin();
    Wire1.begin();
    Wire.setClock(150000); //??? was 400000 will tis said do this
    
    setupTOF(); 


    pinMode(SPEAKER_PIN, OUTPUT);
    
    if (!bno.begin()) {
        Serial.println("NO DEVICE FOUND");
    }

    pinMode(INDUCTIVE_SENSOR_PIN, INPUT);

    bluetooth_setup();

    // IR
    pinMode(IR_SENSOR_PIN, INPUT);
    
    // Initialize TOF setup timer
    lastTOFSetupTime = millis();
}

// ====== Sensor Reading Functions ======
void Sensors::readTOFL1() {
    for (int i = 0; i < sensorCount; i++) {
        if (sensorsL1[i].dataReady()) {
            tofReadings[i] = sensorsL1[i].readRangeContinuousMillimeters();
        }
    }
}

void Sensors::readTOFL0() {
    for (int i = 4; i < TOF_SENSOR_COUNT; i++) {
        tofReadings[i] = sensorsL0[i - 4].readReg16Bit(sensorsL0[i - 4].RESULT_RANGE_STATUS + 10);
    }
}

void Sensors::readRearTOF() {
    rearSensor = sensorsL0[4].readReg16Bit(sensorsL0[4].RESULT_RANGE_STATUS + 10);
    rearSensor = (rearSensor > 800) ? 800 : rearSensor;
}


void Sensors::readIR() {
    switchReadings[2] = !digitalRead(14);
}

void Sensors::readUltrasounds() {
    for (int i = 0; i < ULTRASOUND_COUNT; i++) {
        ultrasoundReadings[i] = ultrasound.getReading(i);
    }
}

void Sensors::readSwitch() {
    switchReadings[0] = io.digitalRead(SX1509_AIO6);
    switchReadings[1] = io.digitalRead(SX1509_AIO5);
    switchReadings[3] = io.digitalRead(SX1509_AIO3);
}

void Sensors::readInductive() {
    metalDetected = digitalRead(INDUCTIVE_SENSOR_PIN) == LOW;
}

void Sensors::updateDistanceSensors() {
    distanceSensorReadings[0] = ultrasound.getReading(1);
    distanceSensorReadings[1] = tofReadings[4];
    distanceSensorReadings[2] = tofReadings[5];
    distanceSensorReadings[3] = tofReadings[6];
    distanceSensorReadings[4] = tofReadings[7];
    distanceSensorReadings[5] = ultrasound.getReading(3);

    for (int i = 0; i < DISTANCE_SENSOR_COUNT; i++) {
        distanceSensorReadings[i] = (distanceSensorReadings[i] > SET_POINT) ? SET_POINT : distanceSensorReadings[i];
        distanceSensorBuf[i].push(distanceSensorReadings[i]);
    }
}

void Sensors::updateTargetSensors() {
    targetSensorReadings[0] = ultrasound.getReading(0);
    targetSensorReadings[1] = ultrasound.getReading(1);
    targetSensorReadings[2] = tofReadings[0];
    targetSensorReadings[3] = tofReadings[1];
    targetSensorReadings[4] = tofReadings[2];
    targetSensorReadings[5] = tofReadings[3];
    targetSensorReadings[6] = ultrasound.getReading(2);
    targetSensorReadings[7] = ultrasound.getReading(3);

    for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
        targetSensorReadings[i] = (targetSensorReadings[i] > DETECTION_SET_POINT) ? DETECTION_SET_POINT : targetSensorReadings[i];
        targetSensorBuf[i].push(targetSensorReadings[i]);
    }
}

void Sensors::checkTimeout() {
    unsigned long currentTime = millis(); 
    
    for (int i = 0; i < TARGET_SENSOR_COUNT; i++) {
        if (targetSensorReadings[i] == 800 || distanceSensorReadings[i] == 2000) {
            continue;  
        }

        if (targetSensorReadings[i] != lastReading[i]) {
            lastReading[i] = targetSensorReadings[i];
            lastUpdateTime[i] = currentTime;  
        }

        if (currentTime - lastUpdateTime[i] >= 10000) { 
            setupTOF(); 
        }
    }
}

// ====== Sensor Filtering ======
void Sensors::filterReadings() {
    for (int i = 0; i < TARGET_SENSOR_COUNT; ++i) {
        //targetSensorReadings[i] = getBufferAverage(targetSensorBuf[i]);
        
    }
    targetSensorReadings[0] = getBufferMedian(targetSensorBuf[0]);
    targetSensorReadings[1] = getBufferMedian(targetSensorBuf[1]);
    targetSensorReadings[2] = getBufferAverage(targetSensorBuf[2]);
    targetSensorReadings[3] = getBufferAverage(targetSensorBuf[3]);
    targetSensorReadings[4] = getBufferAverage(targetSensorBuf[4]);
    targetSensorReadings[5] = getBufferAverage(targetSensorBuf[5]);
    targetSensorReadings[6] = getBufferMedian(targetSensorBuf[6]);
    targetSensorReadings[7] = getBufferMedian(targetSensorBuf[7]);
    distanceSensorReadings[0] = getBufferMedian(distanceSensorBuf[0]);
    distanceSensorReadings[5] = getBufferMedian(distanceSensorBuf[5]);

}

int32_t Sensors::getBufferAverage(const SensorBuffer &buf) {
    if (buf.isEmpty()) return 0;
    int64_t sum = 0;
    for (size_t i = 0; i < buf.size(); i++) sum += buf[i];
    return sum / buf.size();
}

int32_t Sensors::getBufferMedian(const SensorBuffer &buf) {
    if (buf.isEmpty()) return 0;

    std::vector<int32_t> values;
    values.reserve(buf.size());

    for (size_t i = 0; i < buf.size(); ++i) {
        values.push_back(buf[i]);
    }

    std::sort(values.begin(), values.end());

    size_t mid = values.size() / 2;

    if (values.size() % 2 == 0) {
        return (values[mid - 1] + values[mid]) / 2;
    } else {
        return values[mid];
    }
}

// ====== Data Accessors ======
uint32_t Sensors::getDistanceSensor(int index)      { return distanceSensorReadings[index]; }
uint32_t Sensors::getTargetSensor(int index)        { return targetSensorReadings[index]; }
bool Sensors::getSwitch(int index)                  { return switchReadings[index]; }
bool Sensors::getInductive()                        { return metalDetected; }
uint32_t Sensors::getRearSensor()                   { return rearSensor; }

// ====== Sensor Analysis ======
int32_t Sensors::maxSensor() {
    int32_t max = distanceSensorReadings[0];
    for (int i = 0; i < DISTANCE_SENSOR_COUNT; i++) if (distanceSensorReadings[i] > max) max = distanceSensorReadings[i];
    return max;
}

int32_t Sensors::minSensor() {
    int32_t min = distanceSensorReadings[0];
    for (int i = 1; i < DISTANCE_SENSOR_COUNT; i++) if (distanceSensorReadings[i] < min) min = distanceSensorReadings[i];
    return min;
}

int32_t Sensors::maxSensorIndex() {
    int32_t max = distanceSensorReadings[0];
    int idx = 0;
    for (int i = 1; i < DISTANCE_SENSOR_COUNT; i++) {
        if (distanceSensorReadings[i] > max) {
            max = distanceSensorReadings[i];
            idx = i;
        }
    }
    return idx;
}

int32_t Sensors::minSensorIndex() {
    int32_t min = distanceSensorReadings[0];
    int idx = 0;
    for (int i = 1; i < DISTANCE_SENSOR_COUNT; i++) {
        if (distanceSensorReadings[i] < min) {
            min = distanceSensorReadings[i];
            idx = i;
        }
    }
    return idx;
}

// ====== IMU ======
void Sensors::updateIMU() {
    // --- Acceleration ---
    bno.getEvent(&accelEvent, Adafruit_BNO055::VECTOR_ACCELEROMETER);   
    bno.getEvent(&eulerEvent, Adafruit_BNO055::VECTOR_EULER);
    bno.getEvent(&gravityEvent, Adafruit_BNO055::VECTOR_GRAVITY);

    // --- Acceleration ---
    {
        accelXbuf[accelIndex] = accelEvent.acceleration.x;
        accelYbuf[accelIndex] = accelEvent.acceleration.y;
        accelZbuf[accelIndex] = accelEvent.acceleration.z;

        accelIndex = (accelIndex + 1) % N;
        if (accelIndex == 0) accelFilled = true;

        int aCount = accelFilled ? N : accelIndex;
        float aSumX=0, aSumY=0, aSumZ=0;
        for (int i=0; i<aCount; ++i) {
            aSumX += accelXbuf[i];
            aSumY += accelYbuf[i];
            aSumZ += accelZbuf[i];
        }
        accelXsm = aSumX / aCount;
        accelYsm = aSumY / aCount;
        accelZsm = aSumZ / aCount;
    }


    // --- Euler Angles ---
    {
        headingBuf[eulerIndex] = eulerEvent.orientation.x;
        pitchBuf[eulerIndex]   = eulerEvent.orientation.y;
        rollBuf[eulerIndex]    = eulerEvent.orientation.z;

        eulerIndex = (eulerIndex + 1) % N;
        if (eulerIndex == 0) eulerFilled = true;

        int ecount = eulerFilled ? N : eulerIndex;
        float sumH=0, sumP=0, sumR=0;
        for (int i=0; i<ecount; i++) {
            sumH += headingBuf[i];
            sumP += pitchBuf[i];
            sumR += rollBuf[i];
        }
        headingSm = sumH / ecount;
        pitchSm   = sumP / ecount;
        rollSm    = sumR / ecount;
    }
    // --- Gravity Vector ---
    {
        gravityXbuf[gravityIndex] = gravityEvent.acceleration.x;
        gravityYbuf[gravityIndex] = gravityEvent.acceleration.y;
        gravityZbuf[gravityIndex] = gravityEvent.acceleration.z;

        gravityIndex = (gravityIndex + 1) % N;
        bool gWrapped = (gravityIndex == 0);
        if (gWrapped) gravityFilled = true;

        int gCount = gravityFilled ? N : gravityIndex;
        float gSumX=0, gSumY=0, gSumZ=0;
        for (int i=0; i<gCount; ++i) {
            gSumX += gravityXbuf[i];
            gSumY += gravityYbuf[i];
            gSumZ += gravityZbuf[i];
        }
        gravityXsm = gSumX / gCount;
        gravityYsm = gSumY / gCount;
        gravityZsm = gSumZ / gCount;

        if (gWrapped) {
            IsStuck = failSafe.checkIfStuck();
            if (IsStuck) {
                BT.println("** IMU indicates robot may be stuck! **");
            }
        }
    }
}

void Sensors::sendIMUValues() {
    // Readable IMU output: IMU: Pitch=..., Roll=..., Gx=..., Gy=..., Gz=...
    BT.print("IMU: ");
    BT.print("Ax=");   BT.print(getAccelX(), 2); BT.print(", ");
    BT.print("Ay=");   BT.print(getAccelY(), 2); BT.print(", ");
    BT.print("Heading="); BT.print(getHeading(), 2); BT.print(", ");
    BT.print("Gx=");    BT.print(getGravityX(), 2); BT.print(", ");
    BT.print("Gy=");    BT.print(getGravityY(), 2); BT.print(", ");
    BT.print("Gz=");    BT.println(getGravityZ(), 2);
}

// ====== TOF Setup Timer ======
void Sensors::checkTOFSetupTimer() {
    unsigned long currentTime = millis();
    
    // Run TOF setup every 15 seconds (15000ms)
    if (currentTime - lastTOFSetupTime >= 15000) {
        Serial.println("Running periodic TOF setup...");
        setupTOF();
        lastTOFSetupTime = currentTime;
    }
}

