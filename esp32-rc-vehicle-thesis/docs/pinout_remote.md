# Pinout telecomandă ESP32-WROOM-32U

## Joystick-uri

- Joystick throttle VRy: GPIO35
- Joystick steering VRx: GPIO34

## Butoane

- Buton rotație 360°: GPIO32
- Buton claxon: GPIO33
- Buton schimbare RGB: GPIO13
- Buton schimbare tab telemetrie/cameră: GPIO14

## Display TFT ILI9341

- SCLK: GPIO18
- MOSI: GPIO23
- CS: GPIO27
- DC: GPIO26
- RST: GPIO25
- VCC: 3V3
- BL: 3V3
- GND: GND

## Comunicație

- ESP-NOW: canal 1
- Wi-Fi FPV: rețea `RC_CAR_CAM`
- Endpoint cameră: `http://192.168.4.1/jpg`