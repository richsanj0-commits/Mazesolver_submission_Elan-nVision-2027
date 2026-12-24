#include "mouse.h"
#include "motors.h"
#include "sensors.h"

static bool stopPressed() { return digitalRead(PIN_BTN_RUN) == LOW; }

static bool abortMove() {
  motors::stop();
  return false;
}

bool Mouse::begin() {
  motors::begin();
  encoders::begin();
  const bool tofOk = tof::begin();    // also starts the I2C bus
  const bool gyroOk = gyro::begin();
  return tofOk && gyroOk;
}

void Mouse::prepareRun() {
  gyro::calibrate();
  targetYaw_ = 0;
  atStart_ = true;

  // Learn the "centred" side reading from the two walls of the start cell
  int raw[SENSOR_COUNT];
  tof::readAverage(raw);
  if (raw[LEFT] < SIDE_WALL_RAW && raw[RIGHT] < SIDE_WALL_RAW)
    centreRaw_ = (raw[LEFT] + raw[RIGHT]) / 2.0f;
}

Walls Mouse::readWalls() {
  int raw[SENSOR_COUNT];
  tof::readAverage(raw);
  Walls w;
  w.left = raw[LEFT] < SIDE_WALL_RAW;
  w.right = raw[RIGHT] < SIDE_WALL_RAW;
  w.front = raw[FRONT] < FRONT_WALL_RAW ||
            (raw[LEFT_FRONT] < DIAG_WALL_RAW && raw[RIGHT_FRONT] < DIAG_WALL_RAW);
  return w;
}

bool Mouse::move(int quarterTurns) {
  float mm = CELL_MM;
  if (atStart_) {
    if (quarterTurns == 0) {
      mm += START_OFFSET_MM;
    } else if (!forward(START_OFFSET_MM)) {   // reach the cell centre before turning
      return false;
    }
    atStart_ = false;
  }
  if (quarterTurns != 0 && !turn(quarterTurns == 3 ? -90.0f : quarterTurns * 90.0f)) return false;
  return forward(mm);
}

// Steering angle that brings the robot back to the corridor centre, positive = right
float Mouse::wallSteering() const {
  const int left = tof::latest(LEFT), right = tof::latest(RIGHT);
  const bool leftWall = left > 0 && left < SIDE_WALL_RAW;
  const bool rightWall = right > 0 && right < SIDE_WALL_RAW;

  float offCentre = 0;                        // mm, positive = too far right
  if (leftWall && rightWall) offCentre = (left - right) / 2.0f;
  else if (leftWall)         offCentre = left - centreRaw_;
  else if (rightWall)        offCentre = centreRaw_ - right;
  return constrain(-KP_WALL * offCentre, -MAX_WALL_STEER, MAX_WALL_STEER);
}

// Distance: encoders, corrected by the front wall. Direction: gyro + side walls.
bool Mouse::forward(float mm) {
  const uint32_t timeoutMs = 3000 + mm * 15;
  const uint32_t startMs = millis();
  encoders::reset();
  tof::clear();

  while (true) {
    if (stopPressed() || millis() - startMs > timeoutMs) return abortMove();
    tof::poll();
    const float yaw = gyro::yaw();
    const float travelled = encoders::distanceMm();
    const float remaining = mm - BRAKE_LEAD_MM - travelled;
    const bool nearEnd = travelled > 0.65f * mm;

    const int front = tof::latest(FRONT);
    const bool frontWall = front > 0 && front < FRONT_WALL_RAW;
    if (!nearEnd && front > 0 && front < FRONT_ABORT_RAW) return abortMove();
    if (nearEnd && frontWall && front <= FRONT_STOP_RAW) break;
    // Wheels slipped: the front wall is still too far, so creep up to it (60 mm at most)
    const bool creep = frontWall && remaining > -60.0f;
    if (remaining <= 0 && !creep) break;

    float speed = PWM_CRUISE;
    if (remaining < SLOWDOWN_MM)
      speed = PWM_MIN + (PWM_CRUISE - PWM_MIN) * max(remaining, 0.0f) / SLOWDOWN_MM;

    const float headingError = yaw - (targetYaw_ + wallSteering());   // positive = too far right
    const float correction = constrain(KP_HEADING * headingError, -MAX_CORRECTION, MAX_CORRECTION);
    motors::drive(speed - correction, speed + correction);
    delay(2);
  }
  motors::stop();
  return true;
}

// Turn in place to an absolute heading: the error of one turn is corrected by the next
bool Mouse::turn(float degrees) {
  targetYaw_ += degrees;
  const int dir = degrees > 0 ? 1 : -1;
  const uint32_t startMs = millis();

  while (true) {
    if (stopPressed() || millis() - startMs > 4000) return abortMove();
    const float remaining = dir * (targetYaw_ - gyro::yaw()) - TURN_BRAKE_DEG;
    if (remaining <= 0) break;
    float speed = PWM_TURN;
    if (remaining < TURN_SLOW_DEG)
      speed = PWM_MIN + (PWM_TURN - PWM_MIN) * remaining / TURN_SLOW_DEG;
    motors::drive(dir * speed, -dir * speed);
    delayMicroseconds(500);
  }

  // Keep measuring while the robot comes to rest
  motors::brake();
  const uint32_t brakeMs = millis();
  while (millis() - brakeMs < 300) {
    gyro::yaw();
    delayMicroseconds(500);
  }
  motors::drive(0, 0);
  return true;
}
