# All Sensors Test

This sketch checks:

- `5x TCRT5000` edge sensors
- `1x HC-SR04`
- `2x VL53L0X`
- `1x MPU6050`

## Pins used

- Front-left edge -> `GPIO 8`
- Front-right edge -> `GPIO 9`
- Rear-left edge -> `GPIO 10`
- Rear-right edge -> `GPIO 11`
- `HC-SR04 TRIG` -> `GPIO 12`
- `HC-SR04 ECHO` -> `GPIO 13`
- `VL53L0X left XSHUT` -> `GPIO 14`
- Back-middle edge -> `GPIO 18`
- `VL53L0X right XSHUT` -> `GPIO 21`
- `I2C SDA` -> `GPIO 1`
- `I2C SCL` -> `GPIO 2`

## Libraries needed

- `VL53L0X` by Pololu
- `Adafruit MPU6050`
- `Adafruit Unified Sensor`

## Important

- `HC-SR04 ECHO` is `5V`
- use a voltage divider or level shifter before `GPIO 13`

## How to test

1. Upload the sketch.
2. Open Serial Monitor at `115200`.
3. Move each TCRT5000 sensor over the black edge.
4. Put your hand in front of the HC-SR04.
5. Put an object near the left and right VL53L0X sensors.
6. Tilt or move the MPU6050 board and watch the accelerometer and gyro values change.

## If edge sensors read backward

Change:

```cpp
const uint8_t EDGE_TRIGGER_LEVEL = LOW;
```

to:

```cpp
const uint8_t EDGE_TRIGGER_LEVEL = HIGH;
```
