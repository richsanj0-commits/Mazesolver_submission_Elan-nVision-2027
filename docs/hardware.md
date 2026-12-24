# Hardware

The robot is built on a perfboard. All modules are connected with hand-soldered wiring.

## Wiring diagram

```mermaid
flowchart LR
    BAT[3S LiPo<br/>XT60] --> SW[Power switch]
    SW --> DRV[TB6612FNG]
    SW --> BUCK[5 V buck converter]
    BUCK --> ESP[ESP32 DevKitC]
    BUCK --> SENS[5x VL53L0X<br/>MPU6050<br/>encoders]
    ESP -- PWM and direction --> DRV
    DRV --> MOT[2x N20 motor]
    MOT -- encoder A / B --> ESP
    SENS -- I2C --> ESP
    BTN[2 buttons] --> ESP
```

## Pinout (ESP32 GPIO)

| Module | Signal | GPIO |
|---|---|---|
| TB6612FNG, left motor | PWMA / AIN1 / AIN2 | 27 / 14 / 26 |
| TB6612FNG, right motor | PWMB / BIN1 / BIN2 | 32 / 25 / 33 |
| Left encoder | A / B | 34 / 35 |
| Right encoder | A / B | 36 / 39 |
| VL53L0X and MPU6050 | SDA / SCL | 21 / 22 |
| VL53L0X XSHUT | L / LF / F / RF / R | 23 / 19 / 18 / 17 / 16 |
| Buttons (to GND) | BTN1 explore / BTN2 run and stop | 13 / 4 |
| Status LED | On the ESP32 board | 2 |

## Wiring notes

- **Encoders:** GPIO 34, 35, 36 and 39 are input-only and have no internal pull-ups, so each line has a 4.7k resistor to 3.3 V.
- **Distance sensors:** all VL53L0X start with the same I2C address. The XSHUT pins wake them one at a time, and each gets its own address (0x30 to 0x34). The MPU6050 is at 0x68.
- **Buttons:** they use the ESP32 internal pull-ups, so a press reads LOW.
- **ESP32 type:** use a WROOM module. WROVER modules need GPIO 16 and 17 for their own memory.
- **Ground:** battery, motor driver, ESP32 and sensors share one ground.

## Mechanics

| | |
|---|---|
| Robot | 84 x 100 mm |
| Wheel diameter / track width | 34 mm / 75.3 mm |
| Layout | Two driven wheels and a ball caster |
| Sensor directions | Left, 45 degrees left, front, 45 degrees right, right |
