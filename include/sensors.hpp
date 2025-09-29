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
#include <math.h>  
#include <float.h>
#include <algorithm>  // For std::sort
#include <vector>
#include "failSafe.hpp"
  
// ====== Sensors Class Declaration ======
class Sensors {
private:
    // ---- Constants ----
    #define VL53L0X_ADDRESS_START 0x30
    #define VL53L1X_ADDRESS_START 0x35
    #define INDUCTIVE_SENSOR_PIN 25
    #define IR_SENSOR_PIN 14
    #define SPEAKER_PIN 10
    #define BUFF_SIZE 3
    static const uint8_t sensorCount = 4;

    // ---- IO Expander ----
    const byte SX1509_ADDRESS = 0x71;
    SX1509 io;

    // ---- TOF Sensor XSHUT Pins ----
    const uint8_t xshutPinsL0[8] = { 14, 11, 12, 13, 7};
    const uint8_t xshutPinsL1[8] = { 0, 2, 3, 4};


    VL53L0X sensorsL0[sensorCount + 1];
    VL53L1X sensorsL1[sensorCount];

    // ---- Limit Switch Pins (on SX1509) ----
    const byte SX1509_AIO6 = 6;
    const byte SX1509_AIO5 = 5;
    const byte SX1509_AIO3 = 3;

    // ---- IMU ----
    Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire1);
    sensors_event_t data;
    int16_t currentHeading;

    sensors_event_t accelEvent;
    sensors_event_t eulerEvent;
    sensors_event_t gravityEvent;

    struct { double x,y,z; } accel, gravity;
    struct { double heading, pitch, roll; } euler;
    
    static const int N = 10;  // window size

    // accel
    float accelXbuf[N], accelYbuf[N], accelZbuf[N];
    int accelIndex = 0;
    bool accelFilled = false;
    float accelXsm = 0, accelYsm = 0, accelZsm = 0;

    // euler
    float headingBuf[N], pitchBuf[N], rollBuf[N];
    int eulerIndex = 0;
    bool eulerFilled = false;
    float headingSm = 0, pitchSm = 0, rollSm = 0;

    // gravity
    float gravityXbuf[N], gravityYbuf[N], gravityZbuf[N];
    int gravityIndex = 0;
    bool gravityFilled = false;
    float gravityXsm = 0, gravityYsm = 0, gravityZsm = 0;


    // ---- Metal Detection ----
    bool metalDetected;
public:
    // ---- Global Constants ----
    #define SET_POINT 2000
    #define DETECTION_SET_POINT 800
    #define DISTANCE_SENSOR_COUNT 6
    #define TARGET_SENSOR_COUNT 8
    #define TOF_SENSOR_COUNT 8
    #define ULTRASOUND_SENSOR_COUNT 4
    #define SWITCH_COUNT 4

    // ---- Raw Sensor Values ----
    int32_t distanceSensorReadings[DISTANCE_SENSOR_COUNT];
    int32_t targetSensorReadings[TARGET_SENSOR_COUNT];
    int32_t ultrasoundReadings[ULTRASOUND_SENSOR_COUNT];
    int32_t tofReadings[TOF_SENSOR_COUNT];
    bool switchReadings[SWITCH_COUNT];
    int32_t rearSensor;

    // Array to track consecutive zero counts for each sensor
    unsigned long lastUpdateTime[TARGET_SENSOR_COUNT];
    int lastReading[TARGET_SENSOR_COUNT];
    
    // TOF setup timer
    unsigned long lastTOFSetupTime;

    // ---- Filtered Sensor Buffers ----
    using SensorBuffer = CircularBuffer<int32_t, BUFF_SIZE>;
    SensorBuffer targetSensorBuf[TARGET_SENSOR_COUNT];
    SensorBuffer distanceSensorBuf[DISTANCE_SENSOR_COUNT];

    // ====== Setup & Main Read Loop ======
    void setup();
    void setupTOF();
    void readTOFL1();
    void readTOFL0();
    void readRearTOF();
    void readIR();
    void readSwitch();
    void readUltrasounds();
    void readInductive();
    void updateTargetSensors();
    void updateDistanceSensors();
    void checkTimeout();
    void checkTOFSetupTimer();  // Check if TOF setup should be run

    void filterReadings();
    int32_t getBufferAverage(const SensorBuffer &buf);
    int32_t getBufferMedian(const SensorBuffer &buf);

    // ====== Accessor Functions ======
    uint32_t getDistanceSensor(int index);
    uint32_t getTargetSensor(int index);
    bool getInductive();
    bool getSwitch(int index);
    uint32_t getRearSensor();

    // ====== Sensor Data Analysis ======
    int32_t maxSensor();
    int32_t minSensor();
    int32_t minSensorIndex();
    int32_t maxSensorIndex();

        // ====== IMU ======
    void updateIMU();    // call this once per cycle

    // Acceleration (smoothed)
    double getAccelX()   const { return accelXsm; }
    double getAccelY()   const { return accelYsm; }
    double getAccelZ()   const { return accelZsm; }

    // Euler angles (smoothed)
    double getPitch()    const { return pitchSm; }
    double getRoll()     const { return rollSm; }
    double getHeading()  const { return headingSm; }

    // Gravity vector (smoothed)
    double getGravityX() const { return gravityXsm; }
    double getGravityY() const { return gravityYsm; }
    double getGravityZ() const { return gravityZsm; }
    void sendIMUValues();
    bool IsStuck = false;
    bool wrapped = false;

};

// ====== Global Sensors Instance ======
extern Sensors sensors;

// ====== Main Sensor Task ======
void sensorTask();

#endif  // SENSORS_H
