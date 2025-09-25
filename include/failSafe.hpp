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

public:
    void reverseCountIncrement();
    bool reverseTimeout();
    void resetReverseTimeout();
};


extern FailSafe failSafe;

#endif  
