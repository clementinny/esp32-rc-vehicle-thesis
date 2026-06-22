# Pinout vehicul ESP32-S3-CAM

## Cameră OV3660

- XCLK: GPIO15
- SIOD: GPIO4
- SIOC: GPIO5
- Y2: GPIO11
- Y3: GPIO9
- Y4: GPIO8
- Y5: GPIO10
- Y6: GPIO12
- Y7: GPIO18
- Y8: GPIO17
- Y9: GPIO16
- VSYNC: GPIO6
- HREF: GPIO7
- PCLK: GPIO13

## Driver motoare TB6612FNG

- PWMA: GPIO1
- PWMB: GPIO2

## Registru 74HC595

- DATA: GPIO42
- CLOCK: GPIO45
- LATCH: GPIO48

Ieșiri 74HC595:

- Q0: AIN1
- Q1: AIN2
- Q2: BIN1
- Q3: BIN2
- Q4: faruri
- Q5: stopuri
- Q6: RGB roșu
- Q7: RGB verde

## LED RGB

- Roșu: 74HC595 Q6
- Verde: 74HC595 Q7
- Albastru: GPIO41

## Audio MAX98357A

- BCLK: GPIO14
- LRC: GPIO21
- DOUT: GPIO47

## I2C senzori

- SDA: GPIO3
- SCL: GPIO43

Dispozitive I2C:

- VL53L0X: 0x29
- TH06: 0x40
- MPU6500: 0x68 / 0x69

## Senzor Hall

- GPIO44