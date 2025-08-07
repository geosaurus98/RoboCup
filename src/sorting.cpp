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
            weightDetected = sensors.getSwitch(0) || sensors.getSwitch(1);
        }
    }
}

// ====== Sorting FSM Handler ======
void Sorting::testForWeight() {
    update();

    switch (currentSortingState) {
        // --- Idle state ---
        case sortingState::Waiting:
            if (metalDetected || weightDetected) {
                currentSortingState = sortingState::Positioning;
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
                if (metalDetected) {
                    currentSortingState = sortingState::Deposit;
                } else if (weightDetected) {
                    currentSortingState = sortingState::Drop;
                }
                positioning = false;
            }
            break;

        // --- Deposit metal weight ---
        case sortingState::Deposit:
            if (!depositing) {
                depositStartTime = currentTime;
                depositing = true;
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
                if (weightCount > 2) {
                    currentSortingState = sortingState::DumpWeight;
                } else {
                    currentSortingState = sortingState::Waiting;
                }
            }
            break;

        // --- Open gate to dump collected weights ---
        case sortingState::DumpWeight:
           
            if (!dumping) {
                dumpStartTime = currentTime;
                dumping = true;
            }
            movement.openGate();

            if (currentTime - dumpStartTime >= DUMP_PERIOD) {
                movement.closeGate();
                weightCount = 0;
                currentSortingState = sortingState::Waiting;
                reset();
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
