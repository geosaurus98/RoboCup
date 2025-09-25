#include "ultrasound.hpp"

// ====== Global Instance ======
Ultrasound ultrasound;

// ====== ISR State Tracking ======
bool rightUpperReceived;
bool rightLowerReceived;
bool leftUpperReceived;
bool leftLowerReceived;

uint32_t rightUpperTrigTime, rightUpperEchoTime;
uint32_t rightLowerTrigTime, rightLowerEchoTime;
uint32_t leftUpperTrigTime, leftUpperEchoTime;
uint32_t leftLowerTrigTime, leftLowerEchoTime;

// ====== Periodic Task ======
void ultrasoundTask() {
    ultrasound.readUltrasound();
}

// ====== Read All Ultrasound Sensors ======
void Ultrasound::readUltrasound() {
    ultrasoundReadings[3] = readLeftUpperUltra();
    ultrasoundReadings[2] = readLeftLowerUltra();
    ultrasoundReadings[1] = readRightUpperUltra();
    ultrasoundReadings[0] = readRightLowerUltra();
}

// ====== Setup Pin Modes & Interrupts ======
void Ultrasound::setupUltrasound() {
    rightUpperReceived = rightLowerReceived = true;
    leftUpperReceived  = leftLowerReceived  = true;

    pinMode(RIGHT_UPPER_TRIG_PIN, OUTPUT);
    pinMode(RIGHT_LOWER_TRIG_PIN, OUTPUT);
    pinMode(RIGHT_UPPER_ECHO_PIN, INPUT);
    pinMode(RIGHT_LOWER_ECHO_PIN, INPUT);

    pinMode(LEFT_UPPER_TRIG_PIN, OUTPUT);
    pinMode(LEFT_LOWER_TRIG_PIN, OUTPUT);
    pinMode(LEFT_UPPER_ECHO_PIN, INPUT);
    pinMode(LEFT_LOWER_ECHO_PIN, INPUT);

    attachInterrupt(digitalPinToInterrupt(RIGHT_UPPER_ECHO_PIN), rightUpperUltraISR, FALLING);
    attachInterrupt(digitalPinToInterrupt(RIGHT_LOWER_ECHO_PIN), rightLowerUltraISR, FALLING);
    attachInterrupt(digitalPinToInterrupt(LEFT_UPPER_ECHO_PIN),  leftUpperUltraISR,  FALLING);
    attachInterrupt(digitalPinToInterrupt(LEFT_LOWER_ECHO_PIN),  leftLowerUltraISR,  FALLING);
}

// ====== ISRs ======
void rightUpperUltraISR() {
    if (!rightUpperReceived) {
        rightUpperEchoTime = micros();
        rightUpperReceived = true;
    }
}

void rightLowerUltraISR() {
    if (!rightLowerReceived) {
        rightLowerEchoTime = micros();
        rightLowerReceived = true;
    }
}

void leftUpperUltraISR() {
    if (!leftUpperReceived) {
        leftUpperEchoTime = micros();
        leftUpperReceived = true;
    }
}

void leftLowerUltraISR() {
    if (!leftLowerReceived) {
        leftLowerEchoTime = micros();
        leftLowerReceived = true;
    }
}

// ====== Individual Sensor Read Functions ======
int32_t Ultrasound::readRightUpperUltra() {
    if (rightUpperReceived) {
        if (rightUpperEchoTime > rightUpperTrigTime) {
            rightUpperUltraDist = microsecondsToMillimeters(rightUpperEchoTime - rightUpperTrigTime) - 12;
        }
        rightUpperReceived = false;
        rightUpperEchoTime = 0;

        digitalWrite(RIGHT_UPPER_TRIG_PIN, LOW);
        delayMicroseconds(2);
        rightUpperTrigTime = micros();
        digitalWrite(RIGHT_UPPER_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(RIGHT_UPPER_TRIG_PIN, LOW);
    } else if ((micros() - rightUpperTrigTime) > ULTRA_TIMEOUT) {
        rightUpperReceived = true;
        rightUpperEchoTime = 0;
    }
    return rightUpperUltraDist;
}

int32_t Ultrasound::readRightLowerUltra() {
    if (rightLowerReceived) {
        if (rightLowerEchoTime > rightLowerTrigTime) {
            rightLowerUltraDist = microsecondsToMillimeters(rightLowerEchoTime - rightLowerTrigTime) - 12;
        }
        rightLowerReceived = false;
        rightLowerEchoTime = 0;

        digitalWrite(RIGHT_LOWER_TRIG_PIN, LOW);
        delayMicroseconds(2);
        rightLowerTrigTime = micros();
        digitalWrite(RIGHT_LOWER_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(RIGHT_LOWER_TRIG_PIN, LOW);
    } else if ((micros() - rightLowerTrigTime) > ULTRA_TIMEOUT) {
        rightLowerReceived = true;
        rightLowerEchoTime = 0;
    }
    return rightLowerUltraDist;
}

int32_t Ultrasound::readLeftUpperUltra() {
    if (leftUpperReceived) {
        if (leftUpperEchoTime > leftUpperTrigTime) {
            leftUpperUltraDist = microsecondsToMillimeters(leftUpperEchoTime - leftUpperTrigTime) - 12;
        }
        leftUpperReceived = false;
        leftUpperEchoTime = 0;

        digitalWrite(LEFT_UPPER_TRIG_PIN, LOW);
        delayMicroseconds(2);
        leftUpperTrigTime = micros();
        digitalWrite(LEFT_UPPER_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(LEFT_UPPER_TRIG_PIN, LOW);
    } else if ((micros() - leftUpperTrigTime) > ULTRA_TIMEOUT) {
        leftUpperReceived = true;
        leftUpperEchoTime = 0;
    }
    return leftUpperUltraDist;
}

int32_t Ultrasound::readLeftLowerUltra() {
    if (leftLowerReceived) {
        if (leftLowerEchoTime > leftLowerTrigTime) {
            leftLowerUltraDist = microsecondsToMillimeters(leftLowerEchoTime - leftLowerTrigTime) - 12;
        }
        leftLowerReceived = false;
        leftLowerEchoTime = 0;

        digitalWrite(LEFT_LOWER_TRIG_PIN, LOW);
        delayMicroseconds(2);
        leftLowerTrigTime = micros();
        digitalWrite(LEFT_LOWER_TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(LEFT_LOWER_TRIG_PIN, LOW);
    } else if ((micros() - leftLowerTrigTime) > ULTRA_TIMEOUT) {
        leftLowerReceived = true;
        leftLowerEchoTime = 0;
    }
    return leftLowerUltraDist;
}

// ====== Time to Distance Conversion ======
long Ultrasound::microsecondsToMillimeters(long microseconds) {
    return (microseconds * 34L) / 100L / 2L;
}

// ====== Indexed Accessor ======
int32_t Ultrasound::getReading(int index) {
    return ultrasoundReadings[index];
}
