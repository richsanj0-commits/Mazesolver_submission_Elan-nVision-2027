#include "MazeSolver.h"

void MazeSolver::resetPose() {
  pos_ = Cell();
  heading_ = NORTH;
}

void MazeSolver::recordWalls(const Walls &w) {
  if (map_.visited(pos_)) return;
  map_.markVisited(pos_);
  if (w.left)  map_.setWall(pos_, (heading_ + 3) % 4);
  if (w.front) map_.setWall(pos_, heading_);
  if (w.right) map_.setWall(pos_, (heading_ + 1) % 4);
}

// Open neighbour that was not visited yet: left, then front, then right. -1 = none
int MazeSolver::nextUnvisited() const {
  const int order[3] = {3, 0, 1};
  for (int turn : order) {
    const int dir = (heading_ + turn) % 4;
    const Cell n = pos_.neighbour(dir);
    if (map_.inside(n) && !map_.visited(n) && !map_.hasWall(pos_, dir)) return dir;
  }
  return -1;
}

bool MazeSolver::step(int dir) {
  if (!robot_.move((dir - heading_ + 4) % 4)) return false;
  heading_ = dir;
  pos_ = pos_.neighbour(dir);
  return true;
}

// Depth-first search: go into new cells while there are any, otherwise go back one cell
Result MazeSolver::explore() {
  map_.clear();
  resetPose();
  map_.setWall(pos_, SOUTH);                  // the robot starts with its back against a wall
  int depth = 0;

  while (true) {
    recordWalls(robot_.readWalls());
    if (map_.findGoal(pos_)) break;

    int dir = nextUnvisited();
    if (dir >= 0) {
      path_[depth++] = dir;
    } else if (depth > 0) {
      dir = (path_[--depth] + 2) % 4;
    } else {
      return Result::NO_GOAL;                 // everything explored, back at the start
    }
    if (!step(dir)) return Result::STOPPED;
  }

  map_.floodToStart();
  return followFlood();
}

Result MazeSolver::runToGoal() {
  if (!map_.goalKnown()) return Result::NO_GOAL;
  resetPose();
  map_.floodToGoal();
  return followFlood();
}

// Every step goes to a neighbour that is one cell closer to the target
Result MazeSolver::followFlood() {
  while (map_.distance(pos_) != 0) {
    const int dir = map_.downhill(pos_, heading_);
    if (dir < 0) return Result::NO_GOAL;
    if (!step(dir)) return Result::STOPPED;
  }
  return Result::OK;
}
