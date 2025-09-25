#ifndef ULTRASOUND_H
#define ULTRASOUND_H

#include <Arduino.h>

// ====== ISR Declarations (used in .cpp) ======
void rightUpperUltraISR(void);
void rightLowerUltraISR(void);
void leftUpperUltraISR(void);
void leftLowerUltraISR(void);

// ====== Periodic Task Handler ======
void ultrasoundTask(void);

// ====== Ultrasound Class Declaration ======
// Handles 4 ultrasonic sensors (2 on each side) for distance measurement
class Ultrasound {
private:
    // ---- Constants ----
    #define ULTRA_TIMEOUT        30000  // Timeout in microseconds
    #define ULTRASOUND_COUNT     4      // Total number of sensors

    // ---- Pin Definitions ----
    #define RIGHT_UPPER_TRIG_PIN  5
    #define RIGHT_UPPER_ECHO_PIN  4
    #define RIGHT_LOWER_TRIG_PIN  3
    #define RIGHT_LOWER_ECHO_PIN  2
    #define LEFT_UPPER_TRIG_PIN   30
    #define LEFT_UPPER_ECHO_PIN   31
    #define LEFT_LOWER_TRIG_PIN   32
    #define LEFT_LOWER_ECHO_PIN   33

    // ---- Sensor Readings (Raw) ----
    int32_t rightUpperUltraDist;
    int32_t rightLowerUltraDist;
    int32_t leftUpperUltraDist;
    int32_t leftLowerUltraDist;

public:
    // ---- Public Readings Buffer ----
    int32_t ultrasoundReadings[ULTRASOUND_COUNT];

    // ---- Setup ----
    void setupUltrasound(void);

    // ---- Read All Sensors ----
    void readUltrasound();

    // ---- Individual Read Access ----
    int32_t readRightUpperUltra();
    int32_t readRightLowerUltra();
    int32_t readLeftUpperUltra();
    int32_t readLeftLowerUltra();

    // ---- Indexed Access ----
    int32_t getReading(int index);

    // ---- Conversion ----
    long microsecondsToMillimeters(long microseconds);
};

// ====== Global Instance ======
extern Ultrasound ultrasound;

#endif  // ULTRASOUND_H
