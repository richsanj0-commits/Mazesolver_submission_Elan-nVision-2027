#include "MazeMap.h"
#include <string.h>

Cell Cell::neighbour(int dir) const {
  static const int DX[4] = {0, 1, 0, -1};
  static const int DY[4] = {1, 0, -1, 0};
  Cell n;
  n.x = x + DX[dir];
  n.y = y + DY[dir];
  return n;
}

void MazeMap::clear() {
  memset(walls_, 0, sizeof(walls_));
  memset(visited_, 0, sizeof(visited_));
  goalKnown_ = false;
}

bool MazeMap::inside(Cell c) const {
  return c.x >= -ORIGIN && c.x < SIZE - ORIGIN && c.y >= -ORIGIN && c.y < SIZE - ORIGIN;
}

bool MazeMap::visited(Cell c) const { return inside(c) && visited_[c.x + ORIGIN][c.y + ORIGIN]; }

void MazeMap::markVisited(Cell c) {
  if (inside(c)) visited_[c.x + ORIGIN][c.y + ORIGIN] = true;
}

void MazeMap::setWall(Cell c, int dir) {
  if (inside(c)) walls_[c.x + ORIGIN][c.y + ORIGIN] |= 1 << dir;
  Cell n = c.neighbour(dir);
  if (inside(n)) walls_[n.x + ORIGIN][n.y + ORIGIN] |= 1 << ((dir + 2) % 4);
}

bool MazeMap::hasWall(Cell c, int dir) const {
  return !inside(c) || (walls_[c.x + ORIGIN][c.y + ORIGIN] & (1 << dir));
}

bool MazeMap::canMove(Cell c, int dir) const {
  return visited(c) && visited(c.neighbour(dir)) && !hasWall(c, dir);
}

bool MazeMap::findGoal(Cell c) {
  // c can be any of the four cells of the block
  for (int ox = -1; ox <= 0 && !goalKnown_; ox++) {
    for (int oy = -1; oy <= 0 && !goalKnown_; oy++) {
      Cell b;
      b.x = c.x + ox;
      b.y = c.y + oy;
      bool containsStart = (b.x == 0 || b.x == -1) && (b.y == 0 || b.y == -1);
      if (containsStart) continue;
      bool open = canMove(b, NORTH) && canMove(b, EAST) &&
                  canMove(b.neighbour(EAST), NORTH) && canMove(b.neighbour(NORTH), EAST);
      if (open) {
        goal_ = b;
        goalKnown_ = true;
      }
    }
  }
  return goalKnown_;
}

void MazeMap::floodToGoal() {
  const Cell targets[4] = {goal_, goal_.neighbour(NORTH), goal_.neighbour(EAST),
                           goal_.neighbour(NORTH).neighbour(EAST)};
  flood(targets, goalKnown_ ? 4 : 0);
}

void MazeMap::floodToStart() {
  const Cell start;
  flood(&start, 1);
}

void MazeMap::flood(const Cell *targets, int count) {
  static Cell queue[SIZE * SIZE];             // every cell enters the queue at most once
  int head = 0, tail = 0;
  memset(dist_, -1, sizeof(dist_));

  for (int i = 0; i < count; i++) {
    dist_[targets[i].x + ORIGIN][targets[i].y + ORIGIN] = 0;
    queue[tail++] = targets[i];
  }
  while (head < tail) {
    const Cell c = queue[head++];
    for (int dir = 0; dir < 4; dir++) {
      const Cell n = c.neighbour(dir);
      if (!canMove(c, dir) || distance(n) >= 0) continue;
      dist_[n.x + ORIGIN][n.y + ORIGIN] = distance(c) + 1;
      queue[tail++] = n;
    }
  }
}

int MazeMap::distance(Cell c) const { return inside(c) ? dist_[c.x + ORIGIN][c.y + ORIGIN] : -1; }

int MazeMap::downhill(Cell c, int heading) const {
  for (int i = 0; i < 4; i++) {
    const int dir = (heading + i) % 4;        // straight on is checked first: fewer turns
    if (canMove(c, dir) && distance(c.neighbour(dir)) == distance(c) - 1) return dir;
  }
  return -1;
}
