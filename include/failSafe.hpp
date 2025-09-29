#ifndef FAIL_H
#define FAIL_H

// ====== Include Dependencies ======
#include "sensors.hpp"

class FailSafe {
private:
    int reverseCount = 0;
    unsigned long lastReverseTime = 0;  
    unsigned long escapeTimeout = 7000; 
    bool reverseCountExceeded = false;
    float prevGravX = 0, prevGravY = 0, prevGravZ = 0;
    bool firstCheck = true;
    bool isStuck = false;  
    float gravTolXY   = 0.05f;
    float gravTolZ    = 0.08f;
    int   quietNeeded = 2;

    


public:
    void reverseCountIncrement();
    bool reverseTimeout();
    void resetReverseTimeout();
    void OnRamp();
    bool checkIfStuck();
    void Increase_Grav_Tol();
    void Decrease_Grav_Tol();
    void Increase_GravZ_Tol();
    void Decrease_GravZ_Tol();
    void Increase_quietneeded();
    void Decrease_quietneeded();
    float getGravTolXY() const { return gravTolXY; }
    float getGravTolZ() const { return gravTolZ; }
    int   getQuietNeeded() const { return quietNeeded; }

};


extern FailSafe failSafe;

#endif  
