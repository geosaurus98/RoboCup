#ifndef SENSORS_H 
#define SENSORS_H  

// ====== Include Dependencies ======
#include <Adafruit_Sensor.h>
#include <VL53L0X.h>
#include <VL53L1X.h>
#include <SparkFunSX1509.h>
#include <Adafruit_BNO055.h>
#include <Wire.h>
#include <CircularBuffer.hpp>
#include "ultrasound.hpp"
#include <Adafruit_TCS34725.h>

// ====== Colour Data Structure ======
struct Colour {
    uint16_t red;
    uint16_t green;
    uint16_t blue;
    uint16_t clear;
    float normRed;
    float normGreen;
    float normBlue;
};

// ====== Sensors Class Declaration ======
class Sensors {
private:
    // ---- Constants ----
    #define VL53L0X_ADDRESS_START 0x30
    #define VL53L1X_ADDRESS_START 0x35
    #define INDUCTIVE_SENSOR_PIN 25
    #define BUFF_SIZE 3
    static const uint8_t sensorCount = 4;

    // ---- IO Expander ----
    const byte SX1509_ADDRESS = 0x3F;
    SX1509 io;

    // ---- TOF Sensor XSHUT Pins ----
    const uint8_t xshutPinsL0[8] = { 0, 3, 4, 7 };
    const uint8_t xshutPinsL1[8] = { 2, 1, 5, 6 };

    VL53L0X sensorsL0[sensorCount];
    VL53L1X sensorsL1[sensorCount];

    // ---- Limit Switch Pins (on SX1509) ----
    const byte SX1509_AIO6 = 6;
    const byte SX1509_AIO5 = 5;

    // ---- IMU ----
    Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire1);
    sensors_event_t data;
    int16_t currentHeading;

    // ---- Colour Sensor ----
    Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
    Colour baseColour;
    float colour_threshold = 20.0;  // Tunable threshold for base detection

    // ---- Metal Detection ----
    bool metalDetected;

    void initBuses();
    void disableTOFSensors();
    void initVL53L0XSensors();
    void initVL53L1XSensors();
    void initSwitches();
    void initIMU();
    void initColourSensor();
    void initInductiveSensor();



public:
    // ---- Global Constants ----
    #define SET_POINT 3000
    #define DETECTION_SET_POINT 800
    #define SENSOR_COUNT 4
    #define SWITCH_COUNT 2

    // ---- Raw Sensor Values ----
    int32_t sensorReadings[SENSOR_COUNT];
    int32_t targetSensorReadings[SENSOR_COUNT];
    int32_t ultrasoundReadings[SENSOR_COUNT];
    bool switchReadings[SWITCH_COUNT];

    // ---- Filtered Sensor Buffers ----
    using SensorBuffer = CircularBuffer<int32_t, BUFF_SIZE>;
    SensorBuffer targetSensorBuf[SENSOR_COUNT];
    SensorBuffer distanceSensorBuf[SENSOR_COUNT];
    SensorBuffer ultrasoundSensorBuf[ULTRASOUND_COUNT];

    // ====== Setup & Main Read Loop ======
    void setup();
    void readTOF();
    void readIR();
    void readSwitch();
    void readUltrasounds();
    void readInductive();

    void filterReadings();
    int32_t getBufferAverage(const SensorBuffer &buf);

    // ====== Accessor Functions ======
    uint32_t getDistanceSensor(int index);
    uint32_t getTargetSensor(int index);
    uint32_t getUltrasoundSensor(int index);
    bool getInductive();
    bool getSwitch(int index);

    // ====== Sensor Data Analysis ======
    int32_t maxSensor();
    int32_t minSensor();
    int32_t minSensorIndex();
    int32_t maxSensorIndex();

    // ====== IMU ======
    double getAccelX();
    double readIMUHeading();

    // ====== Colour Sensor ======
    void colourSensor();
    void setBaseColour();
    void increaseColourThreshold();
    void decreaseColourThreshold();
    bool atBaseColour();
    void sendColourValues();
};

// ====== Global Sensors Instance ======
extern Sensors sensors;

// ====== Main Sensor Task ======
void sensorTask();

#endif  // SENSORS_H
