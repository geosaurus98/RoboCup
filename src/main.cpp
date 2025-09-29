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

const uint8_t BUTTON_PIN = 23; // Pin for the button
const uint8_t LED_PIN = LED_BUILTIN;    // Pin for the built-in LED

const unsigned long DEBOUNCE_MS = 50;   // debounce window
const unsigned long HOLD_MS     = 300;  // must hold this long to trigger "start"


bool started = false;                   // robot started flag

// debounce state
int lastRaw = HIGH;
int stableState = HIGH;
unsigned long lastChangeMs = 0;
unsigned long pressedAtMs = 0;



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
// Called once when start confirmed
void onStart() {
  Serial.println("Robot STARTED!");
  // Put robot enable code here:
  // - enable motor drivers / set motor enable pin HIGH
  // - set state machine to active
  // - reset timers/odom if required
  // Example:
  // digitalWrite(MOTOR_ENABLE_PIN, HIGH);
  // robotState = RUNNING;
}

// Optional: implement onStop() if you want a stop action
void onStop() {
  Serial.println("Robot STOPPED!");
  // digitalWrite(MOTOR_ENABLE_PIN, LOW);
  // robotState = IDLE;
}


void checkStartButton() {
  int raw = digitalRead(BUTTON_PIN); // HIGH when not pressed, LOW when pressed

  // Detect raw changes and update debounce timer
  if (raw != lastRaw) {
    lastChangeMs = millis();
    lastRaw = raw;
  }

  // If raw has been stable for DEBOUNCE_MS, consider it a stable state
  if ((millis() - lastChangeMs) > DEBOUNCE_MS) {
    if (raw != stableState) {
      stableState = raw;

      if (stableState == LOW) {
        // button pressed — note time
        pressedAtMs = millis();
      } else {
        // button released — check if was held long enough
        if (pressedAtMs != 0) {
          unsigned long heldFor = millis() - pressedAtMs;
          pressedAtMs = 0;
          if (heldFor >= HOLD_MS) {
            // Confirmed start action
            if (!started) {
              started = true;
              onStart();
            } else {
              // Optional: toggle stop on another hold — uncomment if wanted
              started = false;
              onStop();
            }
          } else {
            // too short -> ignore as accidental tap
          }
        }
      }
    }
  }
    // Update LED indicator
  digitalWrite(LED_PIN, started ? HIGH : LOW);
}


void loop() {

  checkStartButton();
  if (started) {
    runner.execute();
  }
  
}




