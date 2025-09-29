#ifndef COLOUR_H
#define COLOUR_H

#include "sensors.hpp"
#include "bluetooth.hpp"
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

enum class ColourType : int {
    green,
    blue,
    black
};

class ColourSensor {
    private:
        // ---- Colour Sensor ----
        Adafruit_TCS34725 tcs = Adafruit_TCS34725(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_4X);
        uint16_t r, g, b, c;
        float nr, ng, nb;
        Colour currentColour;
    public:
        void setup();
        void colourSensor();
        Colour getCurrentColour();    
        ColourType getCurrentColourType();
        void sendColourValues();
};

extern ColourSensor colourSensor;
extern ColourType colourType;

void colourTask();


#endif  