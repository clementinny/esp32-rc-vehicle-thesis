# ESP32 RC vehicle with live video and telemetry

A remote-controlled vehicle and its own handheld remote, built from two ESP32 boards. You drive it while watching its camera, and the remote shows what the sensors measure. My bachelor's thesis project: electronics, firmware and radio link.

[![CI](https://github.com/clementinny/esp32-rc-vehicle-thesis/actions/workflows/ci.yml/badge.svg)](https://github.com/clementinny/esp32-rc-vehicle-thesis/actions/workflows/ci.yml)
**C++17 · FreeRTOS · ESP-NOW · Wi-Fi · I²C · SPI · I²S**

![The telemetry screen of the remote in three states: driving, stopped by an obstacle, and with the link lost](docs/images/remote-screens.png)

*The remote's telemetry screen while driving, in front of an obstacle and without a link. Drawn on a PC by the firmware's own display code, with example values.*

## What it does

- **Drives** with two proportional sticks and differential steering, and spins on the spot at the press of a button
- **Stops by itself** 500 ms after the last command, or when something is closer than 5 cm in front; reversing away still works
- **Streams video** from an OV3660 camera, 320×240, to the remote's display
- **Reports** distance, speed, acceleration, rotation, temperature, humidity and the quality of the radio link, five times per second
- **Makes itself noticed** with engine, reverse, horn and warning sounds from an SD card, headlights, tail lights and an RGB LED

## How it works

```mermaid
flowchart LR
  subgraph R["Remote · ESP32-WROOM-32U"]
    sticks["Sticks, buttons"] --> rc["control task<br/>20 Hz"]
    ui["display loop"] --> tft["TFT 240×320"]
  end
  subgraph V["Vehicle · ESP32-S3-CAM"]
    ctl["control task<br/>100 Hz"] --> sr["74HC595 + TB6612FNG"] --> mot["Motors, lights"]
    sens["sensor task"] --- i2c["VL53L0X · MPU6500<br/>TH06 · Hall"]
    http["video server"] --- cam["OV3660"]
    aud["audio task"] --> amp["MAX98357A"]
    sens -->|distance| ctl
    ctl -->|sound| aud
  end
  rc ==>|"ESP-NOW: commands"| ctl
  sens ==>|"ESP-NOW: telemetry"| ui
  http -->|"Wi-Fi: JPEG over HTTP"| ui
```

## Worth a look

- **A stop that does not wait for the video.** Moving the motors is the job of a single task. Video, sensors and sound run beside it, so a stalled video connection cannot keep the wheels turning. [`vehicle_esp32_s3_cam.ino`](vehicle_esp32_s3_cam/vehicle_esp32_s3_cam.ino)
- **Rules that run on a PC.** Safety, mixing, packets, sensor units and WAV parsing do not depend on the hardware. 14 tests cover them, including clock overflow, damaged files and every stick position. [`rc_core`](libraries/rc_core/src) · [`tests`](tests/test_core.cpp)
- **One definition of the radio protocol,** compiled by both boards. Packets are versioned, checked and counted. [`rc_protocol.h`](libraries/rc_core/src/rc_protocol.h)
- **What the thesis version got wrong.** Its obstacle stop let go at the very moment of contact. How that happened, and seven other problems with their fixes: [design notes](docs/design.md#what-changed-since-the-thesis)

## Hardware

| | Vehicle | Remote |
| --- | --- | --- |
| **Controller** | ESP32-S3-CAM | ESP32-WROOM-32U |
| **Input** | VL53L0X, MPU6500, TH06, Hall sensor, OV3660 | two analog sticks, four buttons |
| **Output** | two DC motors through a TB6612FNG, 74HC595, MAX98357A | 240×320 SPI display |
| **Wiring** | [pinout](docs/pinout_vehicle.md) | [pinout](docs/pinout_remote.md) |

## Status

| Version | State |
| --- | --- |
| [`thesis-v1.0`](https://github.com/clementinny/esp32-rc-vehicle-thesis/tree/thesis-v1.0) | Submitted with the thesis, ran on the vehicle |
| Current | Restructured and corrected. Tested on a PC and compiled for both boards; **not yet driven on the vehicle** |

[Build and flash it](docs/building.md)

## Repository

```text
vehicle_esp32_s3_cam/   firmware of the vehicle
remote_esp32_wroom/     firmware of the remote
libraries/rc_core/      logic shared by both, without hardware
tests/                  tests of the shared logic
tools/                  draws the remote's screen on a PC
docs/                   design notes, wiring, building
```

---

*Rezumat: lucrare de diplomă, „Proiectarea și implementarea unui vehicul RC inteligent bazat pe ESP32, cu telemetrie și transmisie video FPV”. Codul predat odată cu lucrarea este la eticheta [`thesis-v1.0`](https://github.com/clementinny/esp32-rc-vehicle-thesis/tree/thesis-v1.0).*
