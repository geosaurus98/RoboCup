#include <Arduino.h>
#include <TaskScheduler.h>
#include "movement.hpp"
#include "sensors.hpp"
#include "debug.hpp"
#include "fsm.hpp"
#include "controller.hpp"
#include "ultrasound.hpp"
#include "sorting.hpp"
#include "navigation.hpp"
#include "homing.hpp"
#include "colour.hpp"


// Task Invervals (ms)
#define SENSOR_INTERVAL 30
#define MOVEMENT_INTERVAL 50 
#define DEBUG_INTERVAL 50
#define STATE_INTERVAL 25
#define ULTRASOUND_INTERVAL 1 //75  // 13.3Hz - Optimal for HC-SR04 reliability and response speed
#define NAVIGATION_INTERVAL 50
#define SORTING_INTERVAL 150
#define COLOUR_INTERVAL 500


//Tasks
Task sensor_Task(SENSOR_INTERVAL, TASK_FOREVER, &sensorTask);
Task movement_Task(MOVEMENT_INTERVAL, TASK_FOREVER, &movementTask);
Task debug_Task(DEBUG_INTERVAL, TASK_FOREVER, &debugTask);
Task state_Task(STATE_INTERVAL, TASK_FOREVER, &stateTask);
Task ultrasound_Task(ULTRASOUND_INTERVAL, TASK_FOREVER, &ultrasoundTask);
Task navigation_Task(NAVIGATION_INTERVAL, TASK_FOREVER, &navigationTask);
Task sorting_Task(SORTING_INTERVAL, TASK_FOREVER, &sortingTask);
Task colour_Task(COLOUR_INTERVAL, TASK_FOREVER, &colourTask);
Scheduler runner;

void setup() {

  Serial.begin(115200);
  
  runner.init();
  runner.addTask(colour_Task);
  runner.addTask(sensor_Task);
  runner.addTask(movement_Task);
  runner.addTask(debug_Task);
  runner.addTask(state_Task);
  runner.addTask(ultrasound_Task);
  runner.addTask(navigation_Task);
  runner.addTask(sorting_Task);

  
  delay(500);

  colour_Task.enable();
  ultrasound_Task.enable();
  sensor_Task.enable();
  movement_Task.enable();
  debug_Task.enable();
  state_Task.enable();
  ultrasound_Task.enable();
  navigation_Task.enable();
  sorting_Task.enable();
  

  ultrasound.setupUltrasound();
  movement.setup();
  sensors.setup();
  debug.ledSetup();
  debug.displaySetup();
  navigation.setup();
  sorter.setup();
  colourSensor.setup();
  homing.setBaseColour();
}

void loop() {
  runner.execute();
}

