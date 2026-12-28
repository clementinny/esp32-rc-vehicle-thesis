# Remote wiring: ESP32-WROOM-32U

The pins are set in [`config.h`](../remote_esp32_wroom/config.h), those of the display in [`build_opt.h`](../remote_esp32_wroom/build_opt.h).

| Part | Signal | GPIO |
| --- | --- | --- |
| Throttle stick | VRy | 35 |
| Steering stick | VRx | 34 |
| Button: spin on the spot | to ground, internal pull-up | 32 |
| Button: horn | to ground, internal pull-up | 33 |
| Button: RGB colour | to ground, internal pull-up | 13 |
| Button: telemetry / video | to ground, internal pull-up | 14 |
| Display, 240×320 SPI | SCLK | 18 |
| | MOSI | 23 |
| | CS | 27 |
| | DC | 26 |
| | RST | 25 |
| | VCC, backlight | 3V3 |

Both sticks are on ADC1. ADC2 cannot be used while the radio is on.

**Display driver.** The build selects `ST7789_2_DRIVER`. For a panel with the ILI9341 controller, replace that line in `build_opt.h` with `-DILI9341_DRIVER=1`.
