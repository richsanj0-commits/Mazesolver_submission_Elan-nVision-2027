# Hardware

## Pinout (ESP32 GPIO)

| Function | GPIO |
|---|---|
| Left motor PWMA / AIN1 / AIN2 | 27 / 14 / 26 |
| Right motor PWMB / BIN1 / BIN2 | 32 / 25 / 33 (custom PCB: 5) |
| Left encoder A / B | 34 / 35 |
| Right encoder A / B | 36 / 39 |
| I2C SDA / SCL | 21 / 22 |
| VL53L0X XSHUT: L / LF / F / RF / R | 23 / 19 / 18 / 17 / 16 |
| BTN1 explore / BTN2 run and stop | 13 / 4 |
| Status LED | 2 |

Encoder pins are input-only and need external pull-ups to 3.3 V (4.7k).

All VL53L0X sensors start with the same I2C address. The XSHUT pins wake them one at a time, and each gets its own address (0x30 to 0x34). The MPU6050 is at 0x68.

## Power

```
3S LiPo -> XT30 -> switch -+-> TB6612FNG VM -> motors
                           +-> 5 V 3 A buck -> ESP32, ToF sensors, MPU6050, encoders
                                                 +-> 3.3 V (ESP32) -> pull-ups, driver logic
```

## Mechanics

| | |
|---|---|
| Robot | 84 x 100 mm |
| Wheel diameter / track width | 34 mm / 75.3 mm |
| Layout | Two driven wheels at the back, ball caster at the front |
| Sensor directions | Left, 45 degrees left, front, 45 degrees right, right |

## Custom PCB

The robot was developed with hand wiring. We then designed a 2-layer PCB (80.8 x 99.9 mm) that is also the chassis. It uses only through-hole and 0805 parts, so it can be soldered by hand. Electrical and design rule checks (ERC, DRC) report 0 errors.

The PCB also adds battery voltage sensing (GPIO33) and a third button (GPIO15), which this firmware does not use. **Set `USE_CUSTOM_PCB` to 1 in `include/config.h` for this board.**

| Top | Bottom |
|---|---|
| ![PCB top](../hardware/images/pcb_top.png) | ![PCB bottom](../hardware/images/pcb_bottom.png) |

- [Schematic](../hardware/schematic.pdf)
- [Assembly drawing](../hardware/pcb_assembly.pdf)
- [Parts on the board](../hardware/pcb_bom.csv)
