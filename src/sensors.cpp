#include "sensors.h"
#include <VL53L0X.h>
#include <Wire.h>

namespace tof {

static VL53L0X sensor[SENSOR_COUNT];
static int raw[SENSOR_COUNT];

// All sensors power up with the same address: wake them one by one and rename each
bool begin() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  for (uint8_t pin : PIN_XSHUT) {
    pinMode(pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(pin, LOW);
  }
  delay(50);

  bool ok = true;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    digitalWrite(PIN_XSHUT[i], HIGH);
    delay(25);
    sensor[i].setTimeout(100);
    if (!sensor[i].init()) {
      ok = false;
      continue;
    }
    sensor[i].setAddress(TOF_ADDR[i]);
    sensor[i].setMeasurementTimingBudget(33000);
    sensor[i].startContinuous();
  }
  return ok;
}

void clear() {
  for (int &r : raw) r = 0;
}

void poll() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if ((sensor[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) continue;
    raw[i] = sensor[i].readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    sensor[i].writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  }
}

int latest(Sensor s) { return raw[s]; }

void readAverage(int out[SENSOR_COUNT]) {
  constexpr int SAMPLES = 5;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensor[i].readRangeContinuousMillimeters();   // may be from before the stop: not used
    long sum = 0;
    for (int n = 0; n < SAMPLES; n++) sum += sensor[i].readRangeContinuousMillimeters();
    out[i] = sum / SAMPLES;
  }
}

}  // namespace tof

namespace gyro {

static constexpr float LSB_PER_DPS = 65.5f;   // +-500 deg/s range
static uint8_t axis = 2;                      // sensor axis that points up
static int yawSign = -1;
static float bias = 0, yawDeg = 0;
static uint32_t lastUs = 0;

static void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

static bool readInt16(uint8_t reg, int16_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2) != 2) return false;
  const uint8_t high = Wire.read(), low = Wire.read();
  value = (int16_t)((high << 8) | low);
  return true;
}

static float readRate() {
  int16_t v;
  return readInt16(0x43 + 2 * axis, v) ? v : bias;   // failed read = "not turning"
}

bool begin() {
  writeRegister(0x6B, 0x00);                  // wake up
  delay(100);
  writeRegister(0x1A, 0x03);                  // 44 Hz low-pass filter
  writeRegister(0x1B, 0x08);                  // +-500 deg/s

  // Gravity shows which axis points up, so the module can be mounted any way round
  int16_t acc[3];
  for (int i = 0; i < 3; i++)
    if (!readInt16(0x3B + 2 * i, acc[i])) return false;
  axis = 0;
  for (int i = 1; i < 3; i++)
    if (abs(acc[i]) > abs(acc[axis])) axis = i;
  yawSign = acc[axis] > 0 ? -1 : 1;           // the gyro counts left turns as positive
  calibrate();
  return true;
}

void calibrate() {
  constexpr int SAMPLES = 400;
  float sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += readRate();
    delay(2);
  }
  bias = sum / SAMPLES;
  resetYaw();
}

void resetYaw() {
  yawDeg = 0;
  lastUs = micros();
}

float yaw() {
  const float rate = readRate() - bias;
  const uint32_t now = micros();
  yawDeg += yawSign * rate / LSB_PER_DPS * (now - lastUs) * 1e-6f;
  lastUs = now;
  return yawDeg;
}

}  // namespace gyro
