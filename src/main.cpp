// Micromouse maze solver - ESP32
//
//   EXPLORE button : map the maze until the goal (open 2x2) is found, drive back to the start
//   RUN button     : shortest known path from start to goal. During a run = stop
//   LED            : on = running, 3 blinks = run failed or no goal, fast blinking = sensor missing
//
// Before each run: robot in the start cell, back against the wall.
#include <Arduino.h>
#include "config.h"
#include "mouse.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/soc.h"

static Mouse mouse;
static MazeSolver solver(mouse);

static void blink(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(PIN_LED, HIGH);
    delay(ms);
    digitalWrite(PIN_LED, LOW);
    delay(ms);
  }
}

static void waitRelease(uint8_t pin) {
  while (digitalRead(pin) == LOW) delay(10);
  delay(30);
}

static bool pressed(uint8_t pin) {
  if (digitalRead(pin) == HIGH) return false;
  delay(30);                                  // debounce
  if (digitalRead(pin) == HIGH) return false;
  waitRelease(pin);
  return true;
}

static void startRun(Result (MazeSolver::*run)()) {
  digitalWrite(PIN_LED, HIGH);
  delay(1000);                                // time to take the hand away
  mouse.prepareRun();
  const Result result = (solver.*run)();
  digitalWrite(PIN_LED, LOW);
  waitRelease(PIN_BTN_RUN);                   // a "stop" press must not start a new run
  if (result != Result::OK) blink(3, 200);
}

void setup() {
  // The motors and five sensors starting together cause a short supply dip:
  // without this the ESP32 brown-out detector resets the robot
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  pinMode(PIN_BTN_EXPLORE, INPUT_PULLUP);
  pinMode(PIN_BTN_RUN, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  delay(300);
  if (!mouse.begin())
    while (true) blink(1, 80);                // do not drive with a missing sensor
}

void loop() {
  if (pressed(PIN_BTN_EXPLORE)) startRun(&MazeSolver::explore);
  if (pressed(PIN_BTN_RUN)) startRun(&MazeSolver::runToGoal);
}
