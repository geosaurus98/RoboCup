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


// Task Invervals (ms)
#define SENSOR_INTERVAL 0.004
#define MOVEMENT_INTERVAL 0.1 
#define DEBUG_INTERVAL 50
#define STATE_INTERVAL 0.005
#define ULTRASOUND_INTERVAL 0.1
#define NAVIGATION_INTERVAL 0.1
#define SORTING_INTERVAL 0.1


//Tasks
Task sensor_Task(SENSOR_INTERVAL, TASK_FOREVER, &sensorTask);
Task movement_Task(MOVEMENT_INTERVAL, TASK_FOREVER, &movementTask);
Task debug_Task(DEBUG_INTERVAL, TASK_FOREVER, &debugTask);
Task state_Task(STATE_INTERVAL, TASK_FOREVER, &stateTask);
Task ultrasound_Task(ULTRASOUND_INTERVAL, TASK_FOREVER, &ultrasoundTask);
Task navigation_Task(NAVIGATION_INTERVAL, TASK_FOREVER, &navigationTask);
Task sorting_Task(SORTING_INTERVAL, TASK_FOREVER, &sortingTask);

Scheduler runner;

void setup() {

  Serial.begin(115200);
  
  runner.init();

  runner.addTask(sensor_Task);
  runner.addTask(movement_Task);
  runner.addTask(debug_Task);
  runner.addTask(state_Task);
  runner.addTask(ultrasound_Task);
  runner.addTask(navigation_Task);
  runner.addTask(sorting_Task);
  delay(500);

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
  //debug.ledSetup();
  navigation.setup();
  sorter.setup();

}

void loop() {
  runner.execute();
}

