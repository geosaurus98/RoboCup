#ifndef HOMING_H
#define HOMING_H

// ====== Include Dependencies ======
#include "navigation.hpp"
#include "sensors.hpp"
#include "movement.hpp"
#include "sorting.hpp"
#include "debug.hpp"
#include "colour.hpp"

enum class baseState {
    home,
    enemy,
    none
};



class Homing {
private:
    #define START_HEADING 0
    int returnHeading = START_HEADING + 180;
    bool finalDeposit = false;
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
    
    baseState currentBase = baseState::none;
    ColourType currentColour = ColourType::black;
    ColourType baseColour;
    ColourType enemyColour;

};



extern Homing homing; 

#endif 
