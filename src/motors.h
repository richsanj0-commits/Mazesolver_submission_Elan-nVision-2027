// TB6612FNG driver and wheel encoders
#pragma once
#include <Arduino.h>

namespace motors {
void begin();
void drive(int left, int right);   // -255..255, positive = forward
void brake();                      // short brake, wheels locked
void stop();                       // brake, wait until the robot stands still, release
}

namespace encoders {
void begin();
void reset();
float distanceMm();                // average of both wheels since reset()
}
