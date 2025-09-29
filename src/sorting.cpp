#include "sorting.hpp"

// ====== Global Instance ======
Sorting sorter;

// ====== Periodic Task Entry Point ======
void sortingTask() {
    sorter.testForWeight();
   
}

// ====== Setup ======
void Sorting::setup() {
    sorter.reset();
}

// ====== Main Update Loop ======
void Sorting::update() {
    currentTime = millis();

    // Only update sensors if not in action
    if (!(dropping || depositing)) {
        if (!metalDetected) {
            metalDetected = sensors.getInductive();
        }
        if (!weightDetected) {
            weightDetected = sensors.getSwitch(2);
        }
    }

    if (dumping) {
        dumpWeight();
    }
}

// ====== Sorting FSM Handler ======
void Sorting::testForWeight() {
    update();
    snitchHeld();
    switch (currentSortingState) {
        // --- Idle state ---
        case sortingState::Waiting:
            if (metalDetected || weightDetected) {
                currentSortingState = sortingState::Positioning;
                lastActivityTime = currentTime;  // Reset activity timer
            } else if ((currentTime - lastActivityTime) >= AUTO_POSITION_TIMEOUT) {
                // Auto-position after 15 seconds of no activity to unstick weights
                currentSortingState = sortingState::ClearWeight;
                lastActivityTime = currentTime;  // Reset timer to prevent immediate repeat
            }
            break;

        // --- Align weight into position ---
        case sortingState::Positioning:
            if (!positioning) {
                positionStartTime = currentTime;
                positioning = true;
            }
            sorter.positionWeight();
            if (currentTime - positionStartTime >= POSITIONING_PERIOD) {
                if (metalDetected || snitchHeld()) {
                    currentSortingState = sortingState::Deposit;
                } else if (weightDetected) {
                    currentSortingState = sortingState::Drop;
                } else {
                    currentSortingState = sortingState::Waiting;
                    reset();
                }
                positioning = false;
            }
            break;

        // --- Deposit metal weight ---
        case sortingState::Deposit:
            if (!depositing) {
                depositStartTime = currentTime;
                depositing = true;
                lastActivityTime = currentTime;  // Reset activity timer - weight processed
            }
            sorter.depositWeight();

            if (currentTime - depositStartTime >= DEPOSIT_PERIOD) {
                weightCount++;
                currentSortingState = sortingState::ClearWeight;
            }
            break;

        // --- Drop dummy weight ---
        case sortingState::Drop:
            if (!dropping) {
                dropStartTime = currentTime;
                dropping = true;
                lastActivityTime = currentTime;  // Reset activity timer - weight processed
            }
            sorter.dropWeight();

            if (currentTime - dropStartTime >= DROP_PERIOD) {
                currentSortingState = sortingState::ClearWeight;
            }
            break;
        case sortingState::ClearWeight:
            if (!clearing) {
                clearStartTime = currentTime;
                clearing = true;
            }
            clearWeight();

            if (currentTime - clearStartTime >= DROP_PERIOD) {
                reset();
                currentSortingState = sortingState::Waiting;
            }
            break;
    }
}
// ====== Action Functions ======
void Sorting::depositWeight() {
    movement.leftServoMove(0);
    movement.rightServoMove(50);
}

void Sorting::positionWeight() {
    movement.leftServoMove(55);
    movement.rightServoMove(115);
}

void Sorting::dropWeight() {
    movement.rightServoMove(180);
    movement.leftServoMove(140);
}

void Sorting::clearWeight() {
    movement.leftServoMove(65);
    movement.rightServoMove(105);
    
}

void Sorting::dumpWeight() {
    if (!dumping) {
        dumpStartTime = currentTime;
        dumping = true;
    }

    // Open gate immediately
    movement.openGate();

    if (currentTime - dumpStartTime >= DUMP_PERIOD) {
        movement.closeGate();
        weightCount = 0;
        dumping = false;
        reset();
    }
}

// ====== Utility ======
void Sorting::reset() {
    movement.leftServoMove(LEFT_SERVO_RESET);
    movement.rightServoMove(RIGHT_SERVO_RESET);
    //movement.closeGate();
    changeInAngle = 0;
    metalDetected = false;
    weightDetected = false;
    clearing = false;
    depositing = false;
    dropping = false;
    dumping = false;
    wiggling = false;
    lastActivityTime = millis();  // Initialize activity timer
}

sortingState Sorting::getCurrentSortingState() {
    return currentSortingState;
}

int Sorting::getWeightCount() {
    return weightCount;
}

void Sorting::resetWeightCount() {
    weightCount = 0;
}

bool Sorting::snitchHeld() {
    static unsigned long snitchPressStart = 0;
    bool snitchSwitch = sensors.getSwitch(3);
    unsigned long now = millis();
    debug.redLed();
    if (snitchSwitch) {
        if (snitchPressStart == 0) snitchPressStart = now;
        if (now - snitchPressStart >= 5000) {
            
            return true;
        }
    } else {
        snitchPressStart = 0;
    }
    return false;
}
