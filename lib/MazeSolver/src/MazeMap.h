// Wall map and flood fill. Plain C++: no hardware, no Arduino.
#pragma once
#include <stdint.h>

enum Direction : uint8_t { NORTH, EAST, SOUTH, WEST };

struct Cell {
  int x = 0, y = 0;
  Cell neighbour(int dir) const;
};

class MazeMap {
 public:
  // The start cell (0,0) is in the middle of the map, so it can be any corner of
  // a maze of up to 16 x 16 cells.
  static constexpr int SIZE = 32, ORIGIN = 16;

  void clear();
  bool inside(Cell c) const;
  bool visited(Cell c) const;
  void markVisited(Cell c);
  void setWall(Cell c, int dir);              // also sets it on the neighbour's side
  bool hasWall(Cell c, int dir) const;
  bool canMove(Cell c, int dir) const;        // both cells explored and no wall between

  // Goal = open 2x2 block that contains c. Returns true once it is known.
  bool findGoal(Cell c);
  bool goalKnown() const { return goalKnown_; }

  // Breadth-first flood fill: distance (in cells) of every explored cell to the target
  void floodToGoal();
  void floodToStart();
  int distance(Cell c) const;                 // -1 = not reachable
  int downhill(Cell c, int heading) const;    // direction of the next cell, -1 = none

 private:
  uint8_t walls_[SIZE][SIZE] = {};            // bit n = wall on side n
  bool visited_[SIZE][SIZE] = {};
  int16_t dist_[SIZE][SIZE] = {};
  bool goalKnown_ = false;
  Cell goal_;                                 // bottom-left cell of the 2x2 block

  void flood(const Cell *targets, int count);
};
