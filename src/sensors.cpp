#include "sensors.hpp"
#include "bluetooth.hpp"

// ====== Global Sensors Instance ======
Sensors sensors;

// ====== Periodic Sensor Task ======
void sensorTask() {
    sensors.readTOF();
    // sensors.readIR();  // Optional
    sensors.readSwitch();
    sensors.readUltrasounds();
    sensors.readInductive();
    sensors.filterReadings();
    // sensors.colourSensor();  // Optional
    bluetooth_task();  // Check Bluetooth for colour threshold changes
}

// ====== Setup & Initialization ======
void Sensors::setup() {
    initBuses();
    disableTOFSensors();
    initVL53L0XSensors();
    initVL53L1XSensors();
    initSwitches();
    initIMU();
    initColourSensor();
    setBaseColour();  // Calibrate starting colour
    initInductiveSensor();
    bluetooth_setup();
}

void Sensors::initBuses() {
    // Init I2C Buses
    Wire.begin();
    Wire1.begin();
    Wire.setClock(400000);  // Fast I2C

    // Init IO Expander
    io.begin(SX1509_ADDRESS);

}

void Sensors::disableTOFSensors() {
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.pinMode(xshutPinsL0[i], OUTPUT);
        io.digitalWrite(xshutPinsL0[i], LOW);
        io.pinMode(xshutPinsL1[i], OUTPUT);
        io.digitalWrite(xshutPinsL1[i], LOW);
    }
}

void Sensors::initVL53L0XSensors() {
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.digitalWrite(xshutPinsL0[i], HIGH);
        delay(10);
        sensorsL0[i].setTimeout(500);
        if (!sensorsL0[i].init()) {
            Serial.printf("Sensor L0 %d failed to init. Skipping...\n", i);
            continue;
        }
        sensorsL0[i].setMeasurementTimingBudget(40000);
        sensorsL0[i].setAddress(VL53L0X_ADDRESS_START + i);
        sensorsL0[i].startContinuous(50);
    }
}

void Sensors::initVL53L1XSensors() {
    // Initialize VL53L1X sensors
    for (uint8_t i = 0; i < sensorCount; i++) {
        io.digitalWrite(xshutPinsL1[i], HIGH);
        delay(10);
        sensorsL1[i].setTimeout(500);
        if (!sensorsL1[i].init()) {
            Serial.printf("Sensor L1 %d failed to init. Skipping...\n", i);
            continue;
        }
        sensorsL1[i].setAddress(VL53L1X_ADDRESS_START + i);
        sensorsL1[i].setDistanceMode(VL53L1X::Short);
        sensorsL1[i].setMeasurementTimingBudget(20000);
        sensorsL1[i].setROICenter(199);
        sensorsL1[i].setROISize(16, 4);
        sensorsL1[i].startContinuous(50);
    }
}

void Sensors::initSwitches() {
    io.begin(0x3E);  // IO expander for switches
    io.pinMode(SX1509_AIO6, INPUT);
    io.pinMode(SX1509_AIO5, INPUT);
}

void Sensors::initIMU() {
    if (!bno.begin()) {
        Serial.println("NO IMU DEVICE FOUND");
        while (1);
    }
}

void Sensors::initColourSensor() {
    Serial.println("Colour Sensor Test");
    if (tcs.begin(TCS34725_ADDRESS, &Wire1)) {
        Serial.println("TCS34725 Found");
    } else {
        Serial.println("No TCS34725 found ... check your connections");
    }
}

void Sensors::initInductiveSensor() {
    pinMode(INDUCTIVE_SENSOR_PIN, INPUT);
}


// ====== Sensor Reading Functions ======
void Sensors::readTOF() {
    for (int i = 0; i < sensorCount; i++) {
        int32_t r = sensorsL0[i].readRangeContinuousMillimeters();  
        sensorReadings[i] = (r > SET_POINT) ? SET_POINT : r;
        distanceSensorBuf[i].push(sensorReadings[i]);

        if (sensorsL1[i].dataReady()) {
            int32_t tr = sensorsL1[i].readRangeContinuousMillimeters();
            targetSensorReadings[i] = (tr > DETECTION_SET_POINT) ? DETECTION_SET_POINT : tr;
            targetSensorBuf[i].push(targetSensorReadings[i]);
        }
    }
}

void Sensors::readUltrasounds() {
    for (int i = 0; i < SENSOR_COUNT; i++) {
        int32_t ur = ultrasound.getReading(i);
        ultrasoundReadings[i] = (ur > DETECTION_SET_POINT) ? DETECTION_SET_POINT : ur;
        ultrasoundSensorBuf[i].push(ultrasoundReadings[i]);
    }
}

void Sensors::readSwitch() {
    switchReadings[0] = io.digitalRead(SX1509_AIO6);
    switchReadings[1] = io.digitalRead(SX1509_AIO5);
}

void Sensors::readInductive() {
    metalDetected = digitalRead(INDUCTIVE_SENSOR_PIN) == LOW;
}

// ====== Sensor Filtering ======
void Sensors::filterReadings() {
    for (int i = 0; i < sensorCount; ++i) {
        targetSensorReadings[i] = getBufferAverage(targetSensorBuf[i]);
        sensorReadings[i] = getBufferAverage(distanceSensorBuf[i]);
    }
    for (int i = 0; i < ULTRASOUND_COUNT; ++i) {
        ultrasoundReadings[i] = getBufferAverage(ultrasoundSensorBuf[i]);
    }
}

int32_t Sensors::getBufferAverage(const SensorBuffer &buf) {
    if (buf.isEmpty()) return 0;
    int64_t sum = 0;
    for (size_t i = 0; i < buf.size(); i++) sum += buf[i];
    return sum / buf.size();
}

// ====== Data Accessors ======
uint32_t Sensors::getDistanceSensor(int index)      { return sensorReadings[index]; }
uint32_t Sensors::getTargetSensor(int index)        { return targetSensorReadings[index]; }
uint32_t Sensors::getUltrasoundSensor(int index)    { return ultrasoundReadings[index]; }
bool Sensors::getSwitch(int index)                  { return switchReadings[index]; }
bool Sensors::getInductive()                        { return metalDetected; }

// ====== Sensor Analysis ======
int32_t Sensors::maxSensor() {
    int32_t max = sensorReadings[0];
    for (int i = 1; i < sensorCount; i++) if (sensorReadings[i] > max) max = sensorReadings[i];
    return max;
}

int32_t Sensors::minSensor() {
    int32_t min = sensorReadings[0];
    for (int i = 1; i < sensorCount; i++) if (sensorReadings[i] < min) min = sensorReadings[i];
    return min;
}

int32_t Sensors::maxSensorIndex() {
    int32_t max = sensorReadings[0];
    int idx = 0;
    for (int i = 1; i < sensorCount; i++) {
        if (sensorReadings[i] > max) {
            max = sensorReadings[i];
            idx = i;
        }
    }
    return idx;
}

int32_t Sensors::minSensorIndex() {
    int32_t min = sensorReadings[0];
    int idx = 0;
    for (int i = 1; i < sensorCount; i++) {
        if (sensorReadings[i] < min) {
            min = sensorReadings[i];
            idx = i;
        }
    }
    return idx;
}

// ====== IMU ======
double Sensors::getAccelX() {
    bno.getEvent(&data, Adafruit_BNO055::VECTOR_ACCELEROMETER);
    return data.acceleration.x;
}

double Sensors::readIMUHeading() {
    bno.getEvent(&data, Adafruit_BNO055::VECTOR_EULER);
    currentHeading = data.orientation.x;
    return currentHeading;
}

// ====== Colour Sensor ======
void Sensors::colourSensor() {
    uint16_t r, g, b, c;
    tcs.setInterrupt(false); delay(60);
    tcs.getRawData(&r, &g, &b, &c);
    tcs.setInterrupt(true);

    float nr = (c == 0) ? 0 : (float)r / c * 255.0;
    float ng = (c == 0) ? 0 : (float)g / c * 255.0;
    float nb = (c == 0) ? 0 : (float)b / c * 255.0;

    float ct = tcs.calculateColorTemperature(r, g, b);
    float lux = tcs.calculateLux(r, g, b);

    Serial.printf("C:%d R:%d G:%d B:%d | HEX:#%02X%02X%02X | Temp:%.1fK Lux:%.1f | Thresh:%.1f\n",
        c, r, g, b, (int)nr, (int)ng, (int)nb, ct, lux, colour_threshold);

    bool atBase = abs(nr - baseColour.normRed) < colour_threshold &&
                  abs(ng - baseColour.normGreen) < colour_threshold &&
                  abs(nb - baseColour.normBlue) < colour_threshold;

    Serial.print("At Base: "); Serial.println(atBase ? "YES" : "NO");
}

void Sensors::setBaseColour() {
    uint16_t r, g, b, c;
    tcs.setInterrupt(false); delay(60);
    tcs.getRawData(&r, &g, &b, &c);
    tcs.setInterrupt(true);

    baseColour.red = r;
    baseColour.green = g;
    baseColour.blue = b;
    baseColour.clear = c;
    baseColour.normRed = (float)r / c * 255.0;
    baseColour.normGreen = (float)g / c * 255.0;
    baseColour.normBlue = (float)b / c * 255.0;

    Serial.printf("Base Colour Set - R:%d G:%d B:%d C:%d | Norm R:%.1f G:%.1f B:%.1f\n",
        r, g, b, c, baseColour.normRed, baseColour.normGreen, baseColour.normBlue);
}

void Sensors::increaseColourThreshold() {
    colour_threshold += 1;
}

void Sensors::decreaseColourThreshold() {
    colour_threshold -= 1;
    if (colour_threshold < 0) colour_threshold = 0;
}

bool Sensors::atBaseColour() {
    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);
    float nr = (float)r / c * 255.0;
    float ng = (float)g / c * 255.0;
    float nb = (float)b / c * 255.0;

    bool atBase = abs(nr - baseColour.normRed) < colour_threshold &&
                  abs(ng - baseColour.normGreen) < colour_threshold &&
                  abs(nb - baseColour.normBlue) < colour_threshold;

    Serial.printf("At Base Colour: %s | R:%.1f G:%.1f B:%.1f | Thresh:%.1f\n",
        atBase ? "YES" : "NO", nr, ng, nb, colour_threshold);
    return atBase;
}

void Sensors::sendColourValues() {
    uint16_t r, g, b, c;
    tcs.getRawData(&r, &g, &b, &c);

    float nr = (float)r / c * 255.0;
    float ng = (float)g / c * 255.0;
    float nb = (float)b / c * 255.0;

    bool atBase = abs(nr - baseColour.normRed) < colour_threshold &&
                  abs(ng - baseColour.normGreen) < colour_threshold &&
                  abs(nb - baseColour.normBlue) < colour_threshold;

    BT.print("COLOUR,R:"); BT.print((int)nr);
    BT.print(",G:"); BT.print((int)ng);
    BT.print(",B:"); BT.print((int)nb);
    BT.print(",Thresh:"); BT.print(colour_threshold);
    BT.print(",Status:"); BT.println(atBase ? "AT BASE" : "NOT AT BASE");
}
