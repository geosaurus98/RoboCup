#include "homing.hpp"
Homing homing;

void Homing::setBaseColour() {
    baseColour = colourSensor.getCurrentColourType();
    if (baseColour == ColourType::black) {
        baseColour = ColourType::blue; 
    }
    enemyColour = (baseColour == ColourType::blue) ? ColourType::green : ColourType::blue;
}

void Homing::updateBase() {
    colourType = colourSensor.getCurrentColourType();
    if (colourType == baseColour) {
        //debug.greenLed();
        currentBase = baseState::home;
    } else if (colourType == enemyColour) {
        //debug.redLed();
        currentBase = baseState::enemy;
    } else {
        //debug.yellowLed();
        currentBase = baseState::none;
    }
}

bool Homing::shouldReturnToBase() {
    currentTime = millis();
    if (sorter.getWeightCount() >= 1) {
        //return false;
        return true;
    } else {
        return false;
    }
    
}

bool Homing::nearEndOfRound() {
    if (currentTime > 700000 && !finalDeposit) {
        return true;
    } else {
        return false;
    }
}   

bool Homing::atHomeBase() {
    if (currentBase == baseState::home) {
        if (nearEndOfRound()) {
            finalDeposit = true;
        }
        return true;
    }
    return false;
}

bool Homing::atEnemyBase() {
    if (currentBase == baseState::enemy) {
        return true;
    }
    return false;
}

baseState Homing::getCurrentBaseState() {
    return currentBase;
}

ColourType Homing::getHomeColour() {
    return baseColour;
}