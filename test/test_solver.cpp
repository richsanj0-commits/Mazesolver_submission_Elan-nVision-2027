// PC test: runs the robot's solver (lib/MazeSolver) in simulated mazes.
//   g++ -std=c++17 -Ilib/MazeSolver/src test/test_solver.cpp lib/MazeSolver/src/*.cpp -o test_solver
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <random>
#include <vector>
#include "MazeSolver.h"

#define CHECK(cond) \
  do { if (!(cond)) { printf("FAILED line %d: %s\n", __LINE__, #cond); exit(1); } } while (0)

// n x n maze, start in the bottom-left corner
struct Maze {
  int n;
  std::vector<uint8_t> walls;
  explicit Maze(int size) : n(size), walls(size * size, 0xF) {}
  bool contains(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < n && c.y < n; }
  uint8_t &at(Cell c) { return walls[c.y * n + c.x]; }
  bool wall(Cell c, int d) { return at(c) & (1 << d); }
  void open(Cell c, int d) {
    at(c) &= ~(1 << d);
    at(c.neighbour(d)) &= ~(1 << ((d + 2) % 4));
  }
};

// Random maze: every cell reachable, 2x2 goal in the centre, some extra openings (loops)
Maze randomMaze(int n, bool withGoal, int extraOpenings, std::mt19937 &rng) {
  Maze m(n);
  std::vector<bool> seen(n * n, false);
  std::vector<Cell> stack(1);
  seen[0] = true;
  while (!stack.empty()) {
    Cell c = stack.back();
    std::vector<int> options;
    for (int d = 0; d < 4; d++) {
      Cell k = c.neighbour(d);
      if (m.contains(k) && !seen[k.y * n + k.x]) options.push_back(d);
    }
    if (options.empty()) { stack.pop_back(); continue; }
    int d = options[rng() % options.size()];
    m.open(c, d);
    Cell k = c.neighbour(d);
    seen[k.y * n + k.x] = true;
    stack.push_back(k);
  }
  for (int i = 0; i < extraOpenings; i++) {
    Cell c;
    c.x = rng() % n;
    c.y = rng() % n;
    int d = rng() % 4;
    if (m.contains(c.neighbour(d)) && !(c.x == 0 && c.y == 0)) m.open(c, d);
  }
  if (withGoal) {
    Cell g;
    g.x = g.y = n / 2 - 1;
    m.open(g, NORTH);
    m.open(g, EAST);
    m.open(g.neighbour(EAST), NORTH);
    m.open(g.neighbour(NORTH), EAST);
  }
  return m;
}

struct SimRobot : MazeRobot {
  Maze &maze;
  Cell pos;
  int heading = NORTH, moves = 0, stopAfter = -1;
  std::vector<bool> seen;
  explicit SimRobot(Maze &m) : maze(m), seen(m.n * m.n, false) {}
  Walls readWalls() override {
    seen[pos.y * maze.n + pos.x] = true;
    return {maze.wall(pos, (heading + 3) % 4), maze.wall(pos, heading), maze.wall(pos, (heading + 1) % 4)};
  }
  bool move(int turns) override {
    if (moves == stopAfter) return false;
    heading = (heading + turns) % 4;
    CHECK(!maze.wall(pos, heading));          // the robot must never drive into a wall
    pos = pos.neighbour(heading);
    moves++;
    return true;
  }
  bool inOpenBlock() {
    for (int ox = -1; ox <= 0; ox++)
      for (int oy = -1; oy <= 0; oy++) {
        Cell b;
        b.x = pos.x + ox;
        b.y = pos.y + oy;
        if (!maze.contains(b) || !maze.contains(b.neighbour(NORTH).neighbour(EAST))) continue;
        if (!maze.wall(b, NORTH) && !maze.wall(b, EAST) && !maze.wall(b.neighbour(EAST), NORTH) &&
            !maze.wall(b.neighbour(NORTH), EAST)) return true;
      }
    return false;
  }
  // Independent check: shortest way from the start to `to` through cells the robot has seen
  int shortest(Cell to) {
    std::vector<int> dist(maze.n * maze.n, -1);
    std::queue<Cell> q;
    q.push(Cell());
    dist[0] = 0;
    while (!q.empty()) {
      Cell c = q.front();
      q.pop();
      for (int d = 0; d < 4; d++) {
        Cell k = c.neighbour(d);
        if (maze.wall(c, d) || !seen[k.y * maze.n + k.x] || dist[k.y * maze.n + k.x] >= 0) continue;
        dist[k.y * maze.n + k.x] = dist[c.y * maze.n + c.x] + 1;
        q.push(k);
      }
    }
    return dist[to.y * maze.n + to.x];
  }
};

int main() {
  std::mt19937 rng(2027);
  int mazes = 0;
  long exploreMoves = 0, runMoves = 0;
  for (int n : {6, 10, 16}) {
    for (int i = 0; i < 1000; i++, mazes++) {
      Maze maze = randomMaze(n, true, i % 2 ? n : 0, rng);
      SimRobot robot(maze);
      MazeSolver solver(robot);
      CHECK(solver.runToGoal() == Result::NO_GOAL);       // nothing explored yet
      CHECK(solver.explore() == Result::OK);
      CHECK(robot.pos.x == 0 && robot.pos.y == 0);        // came back to the start
      exploreMoves += robot.moves;

      robot.moves = 0;
      robot.heading = NORTH;                              // placed again by hand
      CHECK(solver.runToGoal() == Result::OK);
      CHECK(robot.inOpenBlock());
      CHECK(robot.moves == robot.shortest(robot.pos));    // no shorter way in the known map
      runMoves += robot.moves;
    }
  }

  // No goal: the whole maze is explored and the robot ends at the start
  for (int i = 0; i < 100; i++) {
    Maze maze = randomMaze(10, false, 0, rng);
    SimRobot robot(maze);
    MazeSolver solver(robot);
    CHECK(solver.explore() == Result::NO_GOAL);
    CHECK(robot.pos.x == 0 && robot.pos.y == 0);
    for (bool s : robot.seen) CHECK(s);
  }

  // Stop button in the middle of a run
  Maze maze = randomMaze(10, true, 0, rng);
  SimRobot robot(maze);
  robot.stopAfter = 5;
  MazeSolver solver(robot);
  CHECK(solver.explore() == Result::STOPPED);
  CHECK(robot.moves == 5);

  printf("ALL PASSED: %d mazes with a goal (average %.0f moves to explore, %.0f to run), "
         "100 without a goal, stop test\n",
         mazes, double(exploreMoves) / mazes, double(runMoves) / mazes);
}
