
#include "failSafe.hpp"
#include "sensors.hpp"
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

static int quietCount = 0;

// threshold = how much change we expect to see if moving
// e.g. 0.05 g ≈ 0.5 m/s^2 (tune this experimentally)



bool FailSafe::checkIfStuck() {

    float gx = sensors.getGravityX();
    float gy = sensors.getGravityY();
    float gz = sensors.getGravityZ();


    if (firstCheck) {
        prevGravX = gx; prevGravY = gy; prevGravZ = gz;
        firstCheck = false;
        return false;  // can't decide on the first sample
    }

    // Calculate changes in gravity readings
    float dx = fabs(gx - prevGravX);
    float dy = fabs(gy - prevGravY);
    float dz = fabs(gz - prevGravZ);

    // Update for next call
    prevGravX = gx;
    prevGravY = gy;
    prevGravZ = gz;

    // Movement detection logic
    bool movingXY   = (dx >= gravTolXY) || (dy >= gravTolXY);
    bool rampChange = (dz >= gravTolZ);

    // ---- Stuck state logic ----
    if (isStuck) {
        // Any sign of movement OR being on a ramp → free us
        if (movingXY || rampChange) {
            isStuck = false;
            quietCount = 0;
        }
        return isStuck;
    } else {
        // Only count a "quiet" cycle if there's no XY movement and no ramp indication
        if (!movingXY && !rampChange) {
            if (++quietCount >= quietNeeded) {
                isStuck = true;
                // optional: quietCount = 0; // keep or reset; either is fine
            }
        } else {
            quietCount = 0;
        }
        return isStuck;
    }
}


void FailSafe::Increase_Grav_Tol() {
    gravTolXY += 0.01f;
}
void FailSafe::Decrease_Grav_Tol() {
    gravTolXY -= 0.01f;
}

void FailSafe::Increase_GravZ_Tol() {
    gravTolZ += 0.01f;
}
void FailSafe::Decrease_GravZ_Tol() {
    if(gravTolZ > 0.01f) {
        gravTolZ -= 0.01f;
    }
}

void FailSafe::Increase_quietneeded() {
    quietNeeded += 1;
}

void FailSafe::Decrease_quietneeded() {
    if (quietNeeded > 1) quietNeeded -= 1;
}