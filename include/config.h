// Pins, geometry and tuning values. Everything that depends on the robot is here.
#pragma once
#include <Arduino.h>

// 0 = hand-wired robot, 1 = custom PCB (the right motor BIN2 moves to GPIO5)
#define USE_CUSTOM_PCB 0

// --- Motor driver TB6612FNG ---
constexpr uint8_t PIN_PWMA = 27, PIN_AIN1 = 14, PIN_AIN2 = 26;   // left motor
constexpr uint8_t PIN_PWMB = 32, PIN_BIN1 = 25;                  // right motor
constexpr uint8_t PIN_BIN2 = USE_CUSTOM_PCB ? 5 : 33;
constexpr int PWM_FREQ_HZ = 5000, PWM_BITS = 8;

// --- Encoders (input-only pins, external pull-ups) ---
constexpr uint8_t PIN_ENC_L_A = 34, PIN_ENC_L_B = 35;
constexpr uint8_t PIN_ENC_R_A = 36, PIN_ENC_R_B = 39;
constexpr int ENC_L_DIR = 1, ENC_R_DIR = -1;                     // forward = positive

// --- I2C sensors ---
constexpr uint8_t PIN_SDA = 21, PIN_SCL = 22;
enum Sensor { LEFT, LEFT_FRONT, FRONT, RIGHT_FRONT, RIGHT, SENSOR_COUNT };
constexpr uint8_t PIN_XSHUT[SENSOR_COUNT] = {23, 19, 18, 17, 16};
constexpr uint8_t TOF_ADDR[SENSOR_COUNT]  = {0x30, 0x31, 0x32, 0x33, 0x34};
constexpr uint8_t MPU_ADDR = 0x68;

// --- User interface ---
constexpr uint8_t PIN_BTN_EXPLORE = 13, PIN_BTN_RUN = 4, PIN_LED = 2;

// --- Geometry (measured) ---
constexpr float WHEEL_DIAMETER_MM = 34.0f;
constexpr float COUNTS_PER_REV    = 2772.0f;                     // 4x quadrature, after the gearbox
constexpr float MM_PER_COUNT      = 3.14159265f * WHEEL_DIAMETER_MM / COUNTS_PER_REV;
constexpr float CELL_MM           = 180.0f;
constexpr float START_OFFSET_MM   = 58.0f;   // axle to cell centre with the back against the wall

// --- Straight driving ---
constexpr int   PWM_CRUISE       = 90;
constexpr int   PWM_MIN          = 45;       // slowest speed that always moves the robot
constexpr float SLOWDOWN_MM      = 25.0f;
constexpr float BRAKE_LEAD_MM    = 2.7f;     // distance rolled after braking
constexpr float KP_HEADING       = 3.0f;     // PWM per degree
constexpr float KP_WALL          = 0.15f;    // degrees of steering per mm off-centre
constexpr float MAX_WALL_STEER   = 5.0f;     // degrees
constexpr float MAX_CORRECTION   = 25.0f;    // PWM

// --- Turning ---
constexpr int   PWM_TURN         = 80;
constexpr float TURN_SLOW_DEG    = 25.0f;
constexpr float TURN_BRAKE_DEG   = 4.7f;     // angle turned after braking

// --- Wall detection (raw VL53L0X readings in mm, measured in the maze) ---
constexpr int SIDE_WALL_RAW   = 185;         // left / right closer than this = wall
constexpr int FRONT_WALL_RAW  = 120;         // front closer than this = wall
constexpr int DIAG_WALL_RAW   = 95;          // both diagonals closer than this = wall ahead
constexpr int FRONT_STOP_RAW  = 55;          // front reading at the cell centre
constexpr int FRONT_ABORT_RAW = 60;          // unexpected obstacle in the middle of a move
constexpr int SIDE_CENTRE_RAW = 91;          // side reading when centred (replaced by calibration)
