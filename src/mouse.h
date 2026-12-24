// The real robot: turns solver commands into motion, and sensor readings into walls
#pragma once
#include <MazeSolver.h>
#include "config.h"

class Mouse : public MazeRobot {
 public:
  bool begin();                       // false = a sensor is missing
  void prepareRun();                  // robot in the start cell, standing still
  Walls readWalls() override;
  bool move(int quarterTurns) override;

 private:
  float targetYaw_ = 0;               // absolute heading, a multiple of 90 degrees
  float centreRaw_ = SIDE_CENTRE_RAW;
  bool atStart_ = true;               // still behind the centre of the start cell

  bool forward(float mm);
  bool turn(float degrees);
  float wallSteering() const;
};
