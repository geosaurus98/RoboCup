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

// (add this near the top of colour.cpp, above sendColourValues)
static const char* toString(ColourType t) {
    switch (t) {
        case ColourType::blue:  return "BLUE";
        case ColourType::green: return "GREEN";
        default:                return "BLACK";
    }
}

void ColourSensor::sendColourValues() {
    // Assumes colourSensor() is being called periodically elsewhere
    // and currentColour/colourType are up-to-date.

    // Reclassify using the SAME logic as colourSensor(), in case someone calls
    // sendColourValues() before colourSensor() this cycle.
    ColourType type;
    if (currentColour.normBlue > 80.f) {
        type = ColourType::blue;
    } else if (currentColour.normGreen > 80.f &&
               currentColour.normBlue  < 60.f &&
               currentColour.normRed   < 110.f) {
        type = ColourType::green;
    } else {
        type = ColourType::black;
    }

    // Optional: if you *want* to use the already-decided global, uncomment:
    // type = colourType;

    // Send a tidy, consistent line over Bluetooth (CSV-ish with labels)
    BT.print("COLOUR");
    BT.print(",R:");   BT.print((int)currentColour.red);
    BT.print(",G:");   BT.print((int)currentColour.green);
    BT.print(",B:");   BT.print((int)currentColour.blue);
    BT.print(",C:");   BT.print((int)currentColour.clear);
    BT.print(",NR:");  BT.print(currentColour.normRed,   1);
    BT.print(",NG:");  BT.print(currentColour.normGreen, 1);
    BT.print(",NB:");  BT.print(currentColour.normBlue,  1);
    BT.print(",TYPE:");BT.println(toString(type));
}

