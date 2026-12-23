# MPU6050 Raw I2C Test

This test avoids external sensor libraries and talks to the MPU6050 directly over I2C.

## Pins

- `SDA` -> `GPIO 1`
- `SCL` -> `GPIO 2`

## What it does

- scans the I2C bus
- checks `0x68` and `0x69`
- wakes the MPU6050
- prints raw accelerometer, gyro, and temperature values

## How to use

1. Upload the sketch.
2. Open Serial Monitor at `115200`.
3. Press reset once if Serial Monitor stays blank.
4. Move or tilt the sensor and watch the numbers change.

## If it still does not work

Check:

- `VCC`
- `GND`
- `SDA`
- `SCL`
- whether `AD0` makes the address `0x68` or `0x69`
