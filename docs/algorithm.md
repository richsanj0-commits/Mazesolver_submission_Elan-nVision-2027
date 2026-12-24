# Algorithm

## 1. Map

- The start cell is (0, 0) and the robot's starting direction is north.
- Each cell stores 4 wall bits and a visited flag. A wall is always written to both cells that share it.
- The map is 32 x 32 with the start in the middle, so the start can be any corner of a 16 x 16 maze.

## 2. Exploration: depth-first search

At every new cell:

1. Read the walls on the left, front and right.
2. If the cell completes an open 2 x 2 block, the goal is found.
3. Otherwise move to an unvisited open neighbour, in the order left, front, right.
4. If there is none, go back one cell along the path.

Every reachable cell is visited if needed, so loops and dead ends cannot trap the robot.

## 3. Shortest path: flood fill

A breadth-first search starts at the target with distance 0 and gives every explored cell its distance to the target:

```
4  3  2  1
5  6  1  0   <- target
6  7  2  1
```

(Example without walls drawn.) The robot moves to a neighbour with distance - 1 until it reaches 0. If two neighbours are equal, it prefers to go straight, because turns cost time.

Only explored cells are used, so the robot never relies on a passage it has not seen. The path is the shortest one in the explored part of the maze.

## 4. Motion control

| Task | Method |
|---|---|
| Distance | Wheel encoders, 0.0385 mm per count. A front wall corrects the final position |
| Straight line | Proportional control on the gyro heading |
| Centring | Side sensors shift the target heading by up to 5 degrees |
| Turns | Gyro, to absolute headings (multiples of 90 degrees), so errors do not add up |
| Safety | Timeouts, stop on an unexpected obstacle, stop button |

Turns use the gyro because encoder-only turns were not repeatable: with the same encoder counts, wheel slip gave real angles from 79 to 95 degrees. With the gyro, four 90 degree turns end within 3 degrees.
