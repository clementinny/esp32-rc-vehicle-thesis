// Pins and constants of the remote. Wiring: docs/pinout_remote.md
// The display pins are in build_opt.h, where TFT_eSPI can see them.
#pragma once

#include <stdint.h>

// --- Vehicle -----------------------------------------------------------------
constexpr char kApSsid[] = "RC_CAR_CAM";
constexpr char kApPassword[] = "12345678";
constexpr char kFrameUrl[] = "http://192.168.4.1/jpg";
constexpr uint8_t kRadioChannel = 1;

// --- Controls ----------------------------------------------------------------
constexpr uint8_t kPinThrottle = 35;
constexpr uint8_t kPinSteering = 34;
constexpr uint8_t kPinRotate = 32;
constexpr uint8_t kPinHorn = 33;
constexpr uint8_t kPinRgb = 13;
constexpr uint8_t kPinTab = 14;

// --- Timing ------------------------------------------------------------------
constexpr uint32_t kSendPeriodMs = 50;
constexpr uint32_t kDisplayPeriodMs = 80;
constexpr uint32_t kFramePeriodMs = 180;
constexpr uint32_t kDebounceMs = 250;
constexpr uint32_t kTelemetryTimeoutMs = 1000;
constexpr uint32_t kReconnectPeriodMs = 5000;
constexpr uint16_t kHttpTimeoutMs = 1000;
constexpr int kMaxFrameBytes = 50000;
