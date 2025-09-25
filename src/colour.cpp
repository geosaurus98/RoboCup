#include "colour.hpp"

ColourSensor colourSensor;
ColourType colourType;


void colourTask() {
    colourSensor.colourSensor();
}

// Colour Sensor
void ColourSensor::setup() {    
    Serial.println("Colour Sensor Test");
    if (tcs.begin(TCS34725_ADDRESS, &Wire1)) {
        Serial.println("TCS34725 Found");
    } else {
        Serial.println("No TCS34725 found ... check your connections");
    }
    
    colourSensor();
    delay(60);
    colourSensor();
}

// ====== Colour Sensor ======
void ColourSensor::colourSensor() {

    tcs.getRawData(&r, &g, &b, &c);
    currentColour.clear = c;
    currentColour.red   = r;
    currentColour.green = g;
    currentColour.blue  = b;
    currentColour.normRed   = (float)r / (float)c * 255.0f;
    currentColour.normGreen = (float)g / (float)c * 255.0f;
    currentColour.normBlue  = (float)b / (float)c * 255.0f;

    if (currentColour.normBlue > 80) {
        colourType = ColourType::blue;
    } else if (currentColour.normGreen > 80 && currentColour.normBlue < 60 && currentColour.normRed < 110) {
        colourType = ColourType::green;
    } else {
        colourType = ColourType::black;
    }
}

Colour ColourSensor::getCurrentColour() {
    return currentColour;
}

ColourType ColourSensor::getCurrentColourType() {
    return colourType;
}