# Building and flashing

Used versions: ESP32 Arduino core 3.3.11, Adafruit_VL53L0X 1.2.5, TFT_eSPI 2.5.44 (2.5.43 in CI), TJpg_Decoder 1.1.0.

## With arduino-cli

```sh
arduino-cli core install esp32:esp32@3.3.11
arduino-cli lib install Adafruit_VL53L0X TFT_eSPI TJpg_Decoder

# Vehicle
arduino-cli compile --library libraries/rc_core -b esp32:esp32:esp32s3:PSRAM=opi,PartitionScheme=huge_app,FlashSize=16M vehicle_esp32_s3_cam
arduino-cli upload -p <port> -b esp32:esp32:esp32s3 vehicle_esp32_s3_cam

# Remote
arduino-cli compile --library libraries/rc_core -b esp32:esp32:esp32 remote_esp32_wroom
arduino-cli upload -p <port> -b esp32:esp32:esp32 remote_esp32_wroom
```

`FlashSize` and `PSRAM` depend on the ESP32-S3-CAM board; the ones above are for a board with 16 MB of flash and octal PSRAM.

## With the Arduino IDE

Copy `libraries/rc_core` into the `libraries` folder of your sketchbook, install the three libraries from the Library Manager, then open one of the two sketches. For the vehicle, turn PSRAM on in the Tools menu.

The display is configured by `remote_esp32_wroom/build_opt.h`. Nothing has to be edited inside TFT_eSPI.

**Flash both boards from the same version.** A vehicle ignores commands from a remote with another protocol version.

## Sounds

The vehicle plays four files from the root of the SD card, 16-bit PCM WAV, mono or stereo:

| File | Played |
| --- | --- |
| `engine.wav` | while driving forward |
| `reverse.wav` | while driving backward |
| `horn.wav` | when the horn button is pressed |
| `stop.wav` | when an obstacle holds the vehicle back |

Two sample sounds are in `vehicle_esp32_s3_cam/data/`. Without a card the vehicle drives silently.

## Tests

```sh
g++ -std=c++17 -Wall -Wextra -I libraries/rc_core/src tests/test_core.cpp -o test_core
./test_core
```
