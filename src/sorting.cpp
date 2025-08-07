#include "sorting.hpp"

// ====== Global Instance ======
Sorting sorter;

// ====== Periodic Task Entry Point ======
void sortingTask() {
    sorter.runFSM();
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
            weightDetected = sensors.getSwitch(0) || sensors.getSwitch(1);
        }
    }
}

void Sorting::setState(sortingState newState) {
    if (newState != currentSortingState) {
        Serial.printf("[SORTING FSM] %s → %s\n", sortingStateToString(currentSortingState), sortingStateToString(newState));    }
    currentSortingState = newState;
}


// ====== Sorting FSM Handler ======
void Sorting::runFSM() {
    update();

    switch (currentSortingState) {
        // --- Idle state ---
        case sortingState::Waiting:
            if (metalDetected || weightDetected) {
                setState(sortingState::Positioning);
            }
            break;

        // --- Align weight into position ---
        case sortingState::Positioning:
            positionWeight();
            if (handleTimedAction(positioning, positionStartTime, POSITIONING_PERIOD)) {
                if (metalDetected) {
                    setState(sortingState::Deposit);
                } else if (weightDetected) {
                    setState(sortingState::Drop);
                }
                positioning = false;
            }
            break;

        // --- Deposit metal weight ---
        case sortingState::Deposit:
            depositWeight();

            if (handleTimedAction(depositing, depositStartTime, DEPOSIT_PERIOD)) {
                weightCount++;
                setState(sortingState::ClearWeight);
            }
            break;


        // --- Drop dummy weight --- 
        case sortingState::Drop:
            dropWeight();
            if (handleTimedAction(dropping, dropStartTime, DROP_PERIOD)) {
                setState(sortingState::ClearWeight);
            }
            break;


        case sortingState::ClearWeight:
            clearWeight();
            if (handleTimedAction(clearing, clearStartTime, DROP_PERIOD)) {
                reset();
                if (weightCount > 2) {
                    setState(sortingState::DumpWeight);
                } else {
                    setState(sortingState::Waiting);
                }
            } 
            break;

        // --- Open gate to dump collected weights ---
        case sortingState::DumpWeight:
            movement.openGate();
            if (handleTimedAction(dumping, dumpStartTime, DUMP_PERIOD)) {
                movement.closeGate();
                weightCount = 0;
                setState(sortingState::Waiting);
                reset();
            }          
            break;
    }
}

bool Sorting::handleTimedAction(bool &flag, unsigned long &startTime, uint32_t duration) {
    if (!flag) {
        startTime = currentTime;
        flag = true;
    }
    return (currentTime - startTime >= duration);
}


// ====== Action Functions ======
void Sorting::depositWeight() {
    movement.leftServoMove(0);
    movement.rightServoMove(50);
}

void Sorting::positionWeight() {
    movement.leftServoMove(45);
    movement.rightServoMove(125);
}

void Sorting::dropWeight() {
    movement.rightServoMove(180);
    movement.leftServoMove(140);
}

void Sorting::clearWeight() {
    movement.leftServoMove(70);
    movement.rightServoMove(110);
    
}

// ====== Utility ======
void Sorting::reset() {
    movement.leftServoMove(LEFT_SERVO_RESET);
    movement.rightServoMove(RIGHT_SERVO_RESET);
    movement.closeGate();
    metalDetected = false;
    weightDetected = false;
    clearing = false;
    depositing = false;
    dropping = false;
    dumping = false;

}

sortingState Sorting::getCurrentSortingState() {
    return currentSortingState;
}

int Sorting::getWeightCount() {
    return weightCount;
}

// ---- String Representation ----
const char* Sorting::sortingStateToString(sortingState currentSortingState) {
    switch (currentSortingState) {
        case sortingState::Deposit:     return "Deposit";
        case sortingState::Drop:        return "Drop";
        case sortingState::Waiting:     return "Waiting";
        case sortingState::DumpWeight:  return "Dumping";
        case sortingState::Positioning: return "Positioning";
        case sortingState::ClearWeight: return "ClearWeight";
        default:                        return "Unknown";
    }
}