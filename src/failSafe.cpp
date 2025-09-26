
#include "failSafe.hpp"

FailSafe failSafe;

void failTask() {
}

void FailSafe::reverseCountIncrement() {
    unsigned long currentTime = millis();

    // Increment reverse count when the robot reverses
    if (currentTime - lastReverseTime > 600) {
        reverseCount++;
        Serial.print("YOOOOOOOOOOOOOOOOOOOOOOOOOOOO");
    }
    
    

    // If reverse count exceeds 3, trigger escape
    if (reverseCount > 3) {
        reverseCountExceeded = true;
        return;  // Exit to prevent further processing
    }

    // If 10 seconds have passed since the last reversal, reset the reverse count
    if (currentTime - lastReverseTime >= escapeTimeout) {
        reverseCount = 0;
    }

    // Update the time of the last reversal
    lastReverseTime = currentTime;
}

bool FailSafe::reverseTimeout() {
    return reverseCountExceeded;
}

void FailSafe::resetReverseTimeout() {
    reverseCountExceeded = false;
}

void FailSafe::OnRamp() {
    // Trigger FailSafe escape
}