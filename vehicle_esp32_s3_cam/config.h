// Pins and constants of the vehicle. Wiring: docs/pinout_vehicle.md
#pragma once

#include <stdint.h>

// --- Radio and video ---------------------------------------------------------
// Demonstration credentials of the vehicle's own access point.
constexpr char kApSsid[] = "RC_CAR_CAM";
constexpr char kApPassword[] = "12345678";
constexpr uint8_t kRadioChannel = 1;  // ESP-NOW and Wi-Fi share one radio

// --- Motors: TB6612FNG, direction pins on the 74HC595 ------------------------
constexpr uint8_t kPinPwmLeft = 1;
constexpr uint8_t kPinPwmRight = 2;
constexpr uint8_t kPwmChannelLeft = 2;  // 0 and 1 belong to the camera clock
constexpr uint8_t kPwmChannelRight = 3;
constexpr uint32_t kPwmFrequency = 20000;  // above hearing
constexpr uint8_t kPwmBits = 8;
constexpr int kMaxDuty = 130;             // of 255
constexpr bool kLeftMotorInverted = true;  // the two motors are mounted mirrored

// --- 74HC595 -----------------------------------------------------------------
constexpr uint8_t kPinShiftData = 42;
constexpr uint8_t kPinShiftClock = 45;
constexpr uint8_t kPinShiftLatch = 48;

enum ShiftBit : uint8_t {
  kBitLeftIn1 = 0,
  kBitLeftIn2 = 1,
  kBitRightIn1 = 2,
  kBitRightIn2 = 3,
  kBitHeadlights = 4,
  kBitTaillights = 5,
  kBitRgbRed = 6,
  kBitRgbGreen = 7,
};

constexpr uint8_t kPinRgbBlue = 41;     // the ninth output, straight from the ESP32
constexpr bool kRgbActiveHigh = true;  // false for a common-anode LED

// --- Audio: MAX98357A, WAV files on the SD card ------------------------------
constexpr int kPinI2sClock = 14;
constexpr int kPinI2sWordSelect = 21;
constexpr int kPinI2sData = 47;
constexpr int kPinSdClock = 39;
constexpr int kPinSdCommand = 38;
constexpr int kPinSdData0 = 40;

// --- Sensors -----------------------------------------------------------------
constexpr int kPinI2cData = 3;
constexpr int kPinI2cClock = 43;
constexpr uint8_t kPinHall = 44;
constexpr uint8_t kAddressDistance = 0x29;
constexpr uint8_t kAddressClimate = 0x40;

// --- Timing ------------------------------------------------------------------
constexpr uint32_t kControlPeriodMs = 10;
constexpr uint32_t kDistancePeriodMs = 50;
constexpr uint32_t kSpeedPeriodMs = 500;
constexpr uint32_t kTelemetryPeriodMs = 200;
constexpr uint32_t kClimatePeriodMs = 2000;
constexpr uint32_t kHallDebounceUs = 5000;
