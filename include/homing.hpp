#ifndef ROBOCUP_HOMING_HPP
#define ROBOCUP_HOMING_HPP

// ====== Include Dependencies ======
#include "colour.hpp"      // must be first so ColourType’s members are visible
#include "navigation.hpp"
#include "sensors.hpp"
#include "movement.hpp"
#include "sorting.hpp"
#include "debug.hpp"

enum class ColourType : int;  

enum class baseState {
    home,
    enemy,
    none
};

class Homing {
private:
    #define START_HEADING 0
    int  returnHeading = START_HEADING + 180;
    bool finalDeposit  = false;

public:
    int32_t currentTime;
    void setBaseColour();
    bool shouldReturnToBase();
    bool atHomeBase();
    bool atEnemyBase();
    void updateBase();
    void checkColour();
    bool nearEndOfRound();
    baseState getCurrentBaseState();
    ColourType getHomeColour();

    baseState  currentBase   = baseState::none;
    ColourType currentColour;
    ColourType baseColour;
    ColourType enemyColour;
};

extern Homing homing;

#endif // ROBOCUP_HOMING_HPP
