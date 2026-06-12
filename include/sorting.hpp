#ifndef SORTING_H
#define SORTING_H

// ====== Include Dependencies ======
#include "sensors.hpp"
#include "movement.hpp"

// ====== Sorting Task Runner ======
void sortingTask();

// ====== Sorting States ======
enum class sortingState {
    Deposit,
    Drop,
    Waiting,
    Positioning,
    ClearWeight
};

// ====== Sorting Class ======
// Manages the logic for detecting, positioning, depositing, and dumping weights
class Sorting {
private:
    // ---- Timing Constants (in ms) ----
    #define DEPOSIT_PERIOD     400
    #define DROP_PERIOD        800
    #define POSITIONING_PERIOD 500
    #define SERVO_DELAY        200
    #define DUMP_PERIOD        2500
    #define AUTO_POSITION_TIMEOUT 10000  // Auto-position after 10 seconds of no activity
    #define WIGGLE_START_DELAY 500      // Start wiggling after gate is open
    #define WIGGLE_DURATION    1500     // How long to wiggle for

    // ---- State Flags ----
    bool weightDetected;
    bool metalDetected;
    bool positioning = false;
    bool depositing = false;
    bool dropping = false;
    bool dumping = false;
    bool clearing = false;
    bool wiggling = false;

    // ---- Counters & Timing ----
    int weightCount = 0;
    int changeInAngle = 0;

    unsigned long currentTime = 0;
    unsigned long depositStartTime = 0;
    unsigned long dropStartTime = 0;
    unsigned long dumpStartTime = 0;
    unsigned long positionStartTime = 0;
    unsigned long clearStartTime = 0;
    unsigned long lastActivityTime = 0;  // Last time a weight was detected or processed

    // ---- Current FSM State ----
    sortingState currentSortingState = sortingState::Waiting;

public:
    // ---- Main Sorting Logic ----
    void update();

    // ---- Action Functions ----
    void testForWeight();       // Check sensors for real weight
    void depositWeight();       // Place weight into holding zone
    void dropWeight();          // Drop into goal
    void positionWeight();      // Prepare position before deposit
    void clearWeight();
    void dumpWeight();
    void resetWeightCount(); // Reset the weight count to zero
    bool snitchHeld();

    // ---- Setup & Reset ----
    void setup();
    void reset();

    // ---- Accessors ----
    int getWeightCount();
    sortingState getCurrentSortingState();

    // ---- String Representation ----
    const char* sortingStateToString(sortingState currentSortingState) {
        switch (currentSortingState) {
            case sortingState::Deposit:     return "Deposit";
            case sortingState::Drop:        return "Drop";
            case sortingState::Waiting:     return "Waiting";
            case sortingState::Positioning: return "Positioning";
            default:                        return "Unknown";
        }
    }
};

// ====== Global Instance ======
extern Sorting sorter;

#endif  // SORTING_H
