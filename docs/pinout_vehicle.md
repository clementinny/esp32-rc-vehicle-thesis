# Vehicle wiring: ESP32-S3-CAM

The pins are set in [`config.h`](../vehicle_esp32_s3_cam/config.h), those of the camera in [`camera.cpp`](../vehicle_esp32_s3_cam/camera.cpp).

The camera and the SD card take 17 pins, so the slow outputs are behind a shift register.

| Part | Signal | GPIO |
| --- | --- | --- |
| TB6612FNG motor driver | PWMA (left) | 1 |
| | PWMB (right) | 2 |
| 74HC595 shift register | DATA | 42 |
| | CLOCK | 45 |
| | LATCH | 48 |
| RGB LED | blue | 41 |
| MAX98357A amplifier | BCLK | 14 |
| | LRC | 21 |
| | DIN | 47 |
| I²C bus | SDA | 3 |
| | SCL | 43 |
| Hall sensor on the wheel | output, internal pull-up | 44 |
| SD card, on the board | CLK, CMD, D0 | 39, 38, 40 |

| 74HC595 output | Drives |
| --- | --- |
| Q0, Q1 | left motor direction (AIN1, AIN2) |
| Q2, Q3 | right motor direction (BIN1, BIN2) |
| Q4 | headlights |
| Q5 | tail lights |
| Q6, Q7 | RGB LED, red and green |

| I²C device | Address |
| --- | --- |
| VL53L0X distance sensor | 0x29 |
| TH06 temperature and humidity | 0x40 |
| MPU6500 accelerometer and gyroscope | 0x68 or 0x69 |

| Camera OV3660 | GPIO |
| --- | --- |
| XCLK, PCLK, VSYNC, HREF | 15, 13, 6, 7 |
| SIOD, SIOC | 4, 5 |
| Y2 to Y9 | 11, 9, 8, 10, 12, 18, 17, 16 |
