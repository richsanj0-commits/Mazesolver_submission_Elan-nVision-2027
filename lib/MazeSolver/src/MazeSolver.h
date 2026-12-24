// Maze strategy: explore -> return to start -> shortest-path run.
// It talks to the robot only through MazeRobot, so the same code runs on the
// ESP32 and in the PC test (test/test_solver.cpp).
#pragma once
#include "MazeMap.h"

struct Walls {
  bool left, front, right;
};

class MazeRobot {
 public:
  virtual ~MazeRobot() {}
  virtual Walls readWalls() = 0;
  // Turn clockwise by 0..3 quarter turns, then drive one cell. false = stopped.
  virtual bool move(int quarterTurns) = 0;
};

enum class Result { OK, STOPPED, NO_GOAL };

class MazeSolver {
 public:
  explicit MazeSolver(MazeRobot &robot) : robot_(robot) {}

  // Both runs begin in the start cell, back against the wall (this is "north").
  Result explore();       // map the maze until the goal is found, then drive back to the start
  Result runToGoal();     // shortest known path, start -> goal

  const MazeMap &map() const { return map_; }
  Cell position() const { return pos_; }

 private:
  MazeRobot &robot_;
  MazeMap map_;
  Cell pos_;
  int heading_ = NORTH;
  uint8_t path_[MazeMap::SIZE * MazeMap::SIZE];   // moves made, for backtracking

  void resetPose();
  void recordWalls(const Walls &w);
  int nextUnvisited() const;
  bool step(int dir);
  Result followFlood();
};
