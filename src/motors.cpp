#include "motors.h"
#include "config.h"
#include "soc/gpio_struct.h"

namespace motors {

static constexpr uint8_t CH_LEFT = 0, CH_RIGHT = 1;

void begin() {
  for (uint8_t pin : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  ledcSetup(CH_LEFT, PWM_FREQ_HZ, PWM_BITS);
  ledcSetup(CH_RIGHT, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(PIN_PWMA, CH_LEFT);
  ledcAttachPin(PIN_PWMB, CH_RIGHT);
}

void drive(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  digitalWrite(PIN_AIN1, left < 0);
  digitalWrite(PIN_AIN2, left > 0);
  digitalWrite(PIN_BIN1, right > 0);
  digitalWrite(PIN_BIN2, right < 0);
  ledcWrite(CH_LEFT, abs(left));
  ledcWrite(CH_RIGHT, abs(right));
}

void brake() {
  for (uint8_t pin : {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2}) digitalWrite(pin, HIGH);
  ledcWrite(CH_LEFT, 255);
  ledcWrite(CH_RIGHT, 255);
}

void stop() {
  brake();
  delay(300);
  drive(0, 0);
}

}  // namespace motors

namespace encoders {

static volatile int32_t countL = 0, countR = 0;
static volatile uint8_t stateL = 0, stateR = 0;

// Count change for [previous AB][new AB]; 0 = no move or invalid jump
static const DRAM_ATTR int8_t QUADRATURE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

static inline uint8_t IRAM_ATTR readAB(uint8_t pinA, uint8_t pinB) {
  const uint32_t in = GPIO.in1.val;           // GPIO 32-39 in one read
  return (((in >> (pinA - 32)) & 1) << 1) | ((in >> (pinB - 32)) & 1);
}

static void IRAM_ATTR isrLeft() {
  const uint8_t s = readAB(PIN_ENC_L_A, PIN_ENC_L_B);
  countL += QUADRATURE[(stateL << 2) | s] * ENC_L_DIR;
  stateL = s;
}

static void IRAM_ATTR isrRight() {
  const uint8_t s = readAB(PIN_ENC_R_A, PIN_ENC_R_B);
  countR += QUADRATURE[(stateR << 2) | s] * ENC_R_DIR;
  stateR = s;
}

void begin() {
  for (uint8_t pin : {PIN_ENC_L_A, PIN_ENC_L_B, PIN_ENC_R_A, PIN_ENC_R_B}) pinMode(pin, INPUT);
  stateL = readAB(PIN_ENC_L_A, PIN_ENC_L_B);
  stateR = readAB(PIN_ENC_R_A, PIN_ENC_R_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);
}

void reset() {
  noInterrupts();
  countL = 0;
  countR = 0;
  interrupts();
}

float distanceMm() {
  noInterrupts();
  const int32_t l = countL, r = countR;
  interrupts();
  return (l + r) / 2.0f * MM_PER_COUNT;
}

}  // namespace encoders
