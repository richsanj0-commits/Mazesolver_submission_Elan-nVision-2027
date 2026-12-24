// 5x VL53L0X distance sensors and the MPU6050 gyro on one I2C bus
#pragma once
#include <Arduino.h>
#include "config.h"

namespace tof {
bool begin();                                 // false = a sensor did not answer
void clear();                                 // forget old readings
void poll();                                  // store new readings, never waits
int latest(Sensor s);                         // raw mm, 0 = no reading yet
void readAverage(int out[SENSOR_COUNT]);      // robot standing still
}

namespace gyro {
bool begin();                                 // false = MPU6050 did not answer
void calibrate();                             // robot standing still (0.8 s)
void resetYaw();
float yaw();                                  // degrees, right = positive. Call often
}
