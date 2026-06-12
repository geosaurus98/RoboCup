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


// Task Intervals (ms)
#define SENSOR_INTERVAL 30
#define MOVEMENT_INTERVAL 50 
#define DEBUG_INTERVAL 50
#define STATE_INTERVAL 25
#define ULTRASOUND_INTERVAL 1 //75  // 13.3Hz - Optimal for HC-SR04 reliability and response speed
#define NAVIGATION_INTERVAL 50
#define SORTING_INTERVAL 150
#define COLOUR_INTERVAL 500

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

#define BUZZER_PIN 10

#define NOTE_B0  31
#define NOTE_C1  33
#define NOTE_CS1 35
#define NOTE_D1  37
#define NOTE_DS1 39
#define NOTE_E1  41
#define NOTE_F1  44
#define NOTE_FS1 46
#define NOTE_G1  49
#define NOTE_GS1 52
#define NOTE_A1  55
#define NOTE_AS1 58
#define NOTE_B1  62
#define NOTE_C2  65
#define NOTE_CS2 69
#define NOTE_D2  73
#define NOTE_DS2 78
#define NOTE_E2  82
#define NOTE_F2  87
#define NOTE_FS2 93
#define NOTE_G2  98
#define NOTE_GS2 104
#define NOTE_A2  110
#define NOTE_AS2 117
#define NOTE_B2  123
#define NOTE_C3  131
#define NOTE_CS3 139
#define NOTE_D3  147
#define NOTE_DS3 156
#define NOTE_E3  165
#define NOTE_F3  175
#define NOTE_FS3 185
#define NOTE_G3  196
#define NOTE_GS3 208
#define NOTE_A3  220
#define NOTE_AS3 233
#define NOTE_B3  247
#define NOTE_C4  262
#define NOTE_CS4 277
#define NOTE_D4  294
#define NOTE_DS4 311
#define NOTE_E4  330
#define NOTE_F4  349
#define NOTE_FS4 370
#define NOTE_G4  392
#define NOTE_GS4 415
#define NOTE_A4  440
#define NOTE_AS4 466
#define NOTE_B4  494
#define NOTE_C5  523
#define NOTE_CS5 554
#define NOTE_D5  587
#define NOTE_DS5 622
#define NOTE_E5  659
#define NOTE_F5  698
#define NOTE_FS5 740
#define NOTE_G5  784
#define NOTE_GS5 831
#define NOTE_A5  880
#define NOTE_AS5 932
#define NOTE_B5  988
#define NOTE_C6  1047
#define NOTE_CS6 1109
#define NOTE_D6  1175
#define NOTE_DS6 1245
#define NOTE_E6  1319
#define NOTE_F6  1397
#define NOTE_FS6 1480
#define NOTE_G6  1568
#define NOTE_GS6 1661
#define NOTE_A6  1760
#define NOTE_AS6 1865
#define NOTE_B6  1976
#define NOTE_C7  2093
#define NOTE_CS7 2217
#define NOTE_D7  2349
#define NOTE_DS7 2489
#define NOTE_E7  2637
#define NOTE_F7  2794
#define NOTE_FS7 2960
#define NOTE_G7  3136
#define NOTE_GS7 3322
#define NOTE_A7  3520
#define NOTE_AS7 3729
#define NOTE_B7  3951
#define NOTE_C8  4186
#define NOTE_CS8 4435
#define NOTE_D8  4699
#define NOTE_DS8 4978
#define REST 0

int melody[] = {
  NOTE_AS4, REST, NOTE_AS4, REST, NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_F5, REST, NOTE_F5, REST,
  NOTE_GS5, NOTE_FS5, NOTE_F5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_GS5, NOTE_FS5, NOTE_F5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  NOTE_AS4, NOTE_B4, NOTE_DS5,
  NOTE_AS4, REST, NOTE_AS4, REST,
  REST
};

int durations[] = {
  4, 4, 4, 4, 4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  3, 3, 4,
  4, 4, 4, 4,
  1
};

constexpr int QUARTER_MS = 175;

// --- Player State ---
bool startupPlaying = true;
int  noteIndex = 0;
unsigned long noteStartMs = 0;
int  curDurMs = 0;

// ======================================================
// 🎵 SOUND FUNCTIONS
// ======================================================
void startNote(int freq, int denom) {
  curDurMs = (4 * QUARTER_MS) / (denom > 0 ? denom : 4);
  noteStartMs = millis();

  if (freq == REST) {
    noTone(BUZZER_PIN);
  } else {
    tone(BUZZER_PIN, freq);
  }
}

void updateStartupPlayer() {
  if (!startupPlaying) return;

  unsigned long now = millis();

  if (noteIndex == 0 && curDurMs == 0) {
    startNote(melody[0], durations[0]);
    return;
  }

  if ((now - noteStartMs) >= (unsigned long)(curDurMs * 1.3f)) {
    noTone(BUZZER_PIN);
    noteIndex++;

    if (noteIndex >= (int)(sizeof(durations) / sizeof(durations[0]))) {
      startupPlaying = false;
      noTone(BUZZER_PIN);
      return;
    }

    startNote(melody[noteIndex], durations[noteIndex]);
  }
}

// ======================================================
// 📋 TASKS
// ======================================================
Task sensorTask_T(SENSOR_INTERVAL, TASK_FOREVER, &sensorTask);
Task movementTask_T(MOVEMENT_INTERVAL, TASK_FOREVER, &movementTask);
Task debugTask_T(DEBUG_INTERVAL, TASK_FOREVER, &debugTask);
Task stateTask_T(STATE_INTERVAL, TASK_FOREVER, &stateTask);
Task ultrasoundTask_T(ULTRASOUND_INTERVAL, TASK_FOREVER, &ultrasoundTask);
Task navigationTask_T(NAVIGATION_INTERVAL, TASK_FOREVER, &navigationTask);
Task sortingTask_T(SORTING_INTERVAL, TASK_FOREVER, &sortingTask);
Task colourTask_T(COLOUR_INTERVAL, TASK_FOREVER, &colourTask);

Scheduler runner;

// ======================================================
// ⚙️ SETUP
// ======================================================
void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);

  runner.init();

  // Add tasks
  runner.addTask(sensorTask_T);
  runner.addTask(movementTask_T);
  runner.addTask(debugTask_T);
  runner.addTask(stateTask_T);
  runner.addTask(ultrasoundTask_T);
  runner.addTask(navigationTask_T);
  runner.addTask(sortingTask_T);
  runner.addTask(colourTask_T);

  delay(500);

  // Enable tasks
  sensorTask_T.enable();
  movementTask_T.enable();
  debugTask_T.enable();
  stateTask_T.enable();
  ultrasoundTask_T.enable();
  navigationTask_T.enable();
  sortingTask_T.enable();
  colourTask_T.enable();

  // Module setup
  ultrasound.setupUltrasound();
  movement.setup();
  sensors.setup();
  debug.ledSetup();
  debug.displaySetup();
  navigation.setup();
  sorter.setup();
  colourSensor.setup();
  homing.setBaseColour();

  Serial.println("Setup complete.");
}

// ======================================================
// ▶️ CONTROL HANDLERS
// ======================================================
void onStart() {
  Serial.println("Robot STARTED!");
  movement.startMotors();
}

void onStop() {
  Serial.println("Robot STOPPED!");
  movement.stopMotors();
}

// ======================================================
// 🔘 BUTTON HANDLING
// ======================================================
void checkStartButton() {
  int raw = digitalRead(BUTTON_PIN);

  if (raw != lastRaw) {
    lastChangeMs = millis();
    lastRaw = raw;
  }

  if ((millis() - lastChangeMs) > DEBOUNCE_MS) {
    if (raw != stableState) {
      stableState = raw;

      if (stableState == LOW) {
        pressedAtMs = millis();
      } else {
        if (pressedAtMs != 0) {
          unsigned long heldFor = millis() - pressedAtMs;
          pressedAtMs = 0;

          if (heldFor >= HOLD_MS) {
            started = !started;
            started ? onStart() : onStop();
          }
        }
      }
    }
  }

  digitalWrite(LED_PIN, started ? HIGH : LOW);
}

// ======================================================
// 🔁 MAIN LOOP
// ======================================================
void loop() {
  checkStartButton();

  if (started) {
    // updateStartupPlayer(); // optional
    runner.execute();
  }
}