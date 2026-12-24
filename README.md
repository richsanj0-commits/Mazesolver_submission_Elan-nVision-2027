# Micromouse Maze Solver

**Elan & nVision 2027 submission | Team ARC, KPRIET**

An autonomous ESP32 robot that enters an unknown maze, maps it with five laser distance sensors, finds the goal and then drives the shortest known path to it.

<p align="center">
  <img src="hardware/images/robot_cad.png" width="48%" alt="Robot CAD">
  <img src="hardware/images/pcb_top.png" width="36%" alt="Custom PCB">
</p>

| | |
|---|---|
| **Controller** | ESP32, C++ (Arduino, PlatformIO) |
| **Size** | 84 x 100 mm, 34 mm wheels |
| **Maze** | 180 mm cells, up to 16 x 16 |
| **Algorithm** | Depth-first exploration + flood fill (BFS) shortest path |
| **Result** | 3rd place in a micromouse competition, November 2026 |

## How it works

```mermaid
flowchart LR
    A[Read walls<br/>5x ToF] --> B[Update map]
    B --> C{Open 2x2<br/>goal found?}
    C -- no --> D[Go to an unvisited cell<br/>left, front, right<br/>or go back one cell]
    D --> A
    C -- yes --> E[Flood fill<br/>return to start]
    E --> F[Flood fill<br/>shortest run to goal]
```

1. **Explore:** the robot visits new cells depth-first and stores every wall it sees.
2. **Detect the goal:** an open 2 x 2 block of cells. Its position does not need to be known in advance.
3. **Return:** flood fill gives the shortest explored path back to the start.
4. **Run:** flood fill from the goal, then the robot always moves to the neighbour that is one cell closer.

Details: [docs/algorithm.md](docs/algorithm.md)

## Hardware

| Part | Qty | Purpose |
|---|---|---|
| ESP32 DevKitC, 38-pin (WROOM-32) | 1 | Main controller |
| N20 12 V 300 rpm gear motor with magnetic encoder | 2 | Drive and distance (2772 counts per wheel turn) |
| TB6612FNG | 1 | Dual motor driver |
| VL53L0X time-of-flight sensor | 5 | Walls: left, left-front, front, right-front, right |
| MPU6050 | 1 | Gyro for turns and straight driving |
| 5 V 3 A buck converter | 1 | Logic and sensor supply |
| 3S LiPo (11.1 V) with XT30 | 1 | Battery |
| Ball caster, push buttons, power switch | - | Support and user interface |

Pinout, power and PCB: [docs/hardware.md](docs/hardware.md)

## Repository

```
include/config.h      pins, geometry and tuning values
lib/MazeSolver/       map, flood fill and strategy (no hardware code)
src/motors.*          motor driver and encoders
src/sensors.*         distance sensors and gyro
src/mouse.*           straight drive, turns, wall detection
src/main.cpp          buttons, LED and run control
test/test_solver.cpp  solver test on a PC
hardware/             schematic, PCB drawings and parts list
docs/                 algorithm and hardware details
```

## Build and run

1. Open the folder in VS Code with PlatformIO and press **Upload** (or run `pio run -t upload`).
2. Put the robot in the start cell with its back against the wall and switch it on. Keep it still while it starts.
3. Press **EXPLORE** (BTN1). The robot maps the maze, finds the goal and returns to the start.
4. Place it against the back wall again and press **RUN** (BTN2). It drives the shortest known path.

BTN2 stops the robot during a run. The map is kept until power-off.

LED: on = running, 3 blinks = stopped or no goal, fast blinking = a sensor is missing.

## Solver test

The solver is separate from the hardware code, so exactly the same files run on a PC:

```
g++ -std=c++17 -Ilib/MazeSolver/src test/test_solver.cpp lib/MazeSolver/src/*.cpp -o test_solver
./test_solver
```

It solves 3000 random mazes (6 x 6, 10 x 10 and 16 x 16). In each one it checks that the robot never drives into a wall, finds the goal, returns to the start and takes the shortest path through the explored cells.

This repository contains the baseline version of our solver. The speed-tuned competition build is kept separately.
