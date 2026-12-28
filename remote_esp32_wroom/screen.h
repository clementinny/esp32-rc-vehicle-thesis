// The telemetry screen, 240x320.
//
// Written against any class with the TFT_eSPI drawing calls, so tools/ can draw
// the same screen on a PC and save it as an image.
#pragma once

#include <rc_core.h>
#include <stdio.h>

namespace screen {

constexpr uint16_t kBlack = 0x0000;
constexpr uint16_t kWhite = 0xFFFF;
constexpr uint16_t kGrey = 0x8410;
constexpr uint16_t kDarkGrey = 0x4208;
constexpr uint16_t kGreen = 0x07E0;
constexpr uint16_t kYellow = 0xFFE0;
constexpr uint16_t kRed = 0xF800;
constexpr uint16_t kCyan = 0x07FF;

struct Model {
  rc::TelemetryPacket telemetry;
  bool telemetry_fresh;
  int throttle;
  int steering;
  bool rotate;
  bool horn;
  uint8_t rgb_mode;
  uint32_t packets_sent;
};

// Text of a fixed width overwrites the previous value without flicker.
template <typename Display>
void text(Display &tft, int x, int y, int size, uint16_t color, int width, const char *value) {
  char padded[41];
  snprintf(padded, sizeof(padded), "%-*s", width, value);
  tft.setTextSize(size);
  tft.setTextColor(color, kBlack);
  tft.setCursor(x, y);
  tft.print(padded);
}

template <typename Display>
void label(Display &tft, int x, int y, const char *value) {
  text(tft, x, y, 1, kGrey, 0, value);
}

template <typename Display>
void bar(Display &tft, int x, int y, int w, int h, int value) {
  const int center = x + w / 2;
  const int filled = rc::clampInt(rc::absInt(value), 0, 255) * (w / 2 - 3) / 255;
  const int left = value < 0 ? center - filled : center;

  tft.fillRect(x + 2, y + 2, left - x - 2, h - 4, kBlack);
  tft.fillRect(left, y + 2, filled, h - 4, value < 0 ? kYellow : kGreen);
  tft.fillRect(left + filled, y + 2, x + w - 2 - left - filled, h - 4, kBlack);
  tft.fillRect(center, y + 1, 1, h - 2, kDarkGrey);
}

template <typename Display>
void drawFrame(Display &tft) {
  tft.fillScreen(kBlack);
  text(tft, 10, 8, 2, kCyan, 0, "TELEMETRY");

  label(tft, 10, 36, "DISTANCE");
  label(tft, 130, 36, "SPEED");
  label(tft, 10, 82, "REVERSE / FORWARD");
  tft.drawRect(10, 94, 220, 18, kDarkGrey);
  label(tft, 10, 122, "LEFT / RIGHT");
  tft.drawRect(10, 134, 220, 18, kDarkGrey);

  label(tft, 10, 166, "TEMP");
  label(tft, 130, 166, "HUMIDITY");
  label(tft, 10, 184, "SOUND");
  label(tft, 130, 184, "LIGHT");

  label(tft, 82, 206, "X");
  label(tft, 136, 206, "Y");
  label(tft, 190, 206, "Z");
  label(tft, 10, 222, "GYRO dps");
  label(tft, 10, 238, "ACCEL g");

  label(tft, 10, 262, "WHEEL TURNS");
  label(tft, 130, 262, "SENT");
}

inline const char *audioName(uint8_t state) {
  switch (state) {
    case rc::kAudioNone: return "-";
    case rc::kAudioEngine: return "engine";
    case rc::kAudioReverse: return "reverse";
    case rc::kAudioHorn: return "horn";
    case rc::kAudioStop: return "warning";
    default: return "?";
  }
}

// Fixed-point value -> text, without the size of floating-point printf.
inline void formatFixed(char *out, size_t size, long value, long scale, int digits) {
  const long magnitude = value < 0 ? -value : value;
  snprintf(out, size, "%s%ld.%0*ld", value < 0 ? "-" : "", magnitude / scale, digits,
           magnitude % scale);
}

template <typename Display>
void drawValues(Display &tft, const Model &model) {
  const rc::TelemetryPacket &t = model.telemetry;
  const bool fresh = model.telemetry_fresh;
  const bool blocked = fresh && (t.flags & rc::kFlagObstacle);
  const uint16_t normal = fresh ? kWhite : kDarkGrey;  // old values are shown as old
  char value[24];
  char number[16];

  if (t.distance_mm == rc::kNoSensor) {
    snprintf(value, sizeof(value), "no sensor");
  } else if (t.distance_mm == rc::kOutOfRange) {
    snprintf(value, sizeof(value), "clear");
  } else {
    snprintf(value, sizeof(value), "%u mm", static_cast<unsigned>(t.distance_mm));
  }
  text(tft, 10, 50, 2, blocked ? kRed : normal, 9, value);

  formatFixed(number, sizeof(number), t.speed_mm_s / 10, 100, 2);
  snprintf(value, sizeof(value), "%s m/s", number);
  text(tft, 130, 50, 2, normal, 8, value);

  bar(tft, 10, 94, 220, 18, model.throttle);
  bar(tft, 10, 134, 220, 18, -model.steering);  // positive steering is to the left

  if (t.flags & rc::kFlagClimateOk) {
    formatFixed(number, sizeof(number), t.temp_c_x100 / 10, 10, 1);
    snprintf(value, sizeof(value), "%s C", number);
    text(tft, 58, 166, 1, normal, 9, value);
    formatFixed(number, sizeof(number), t.humidity_x100 / 10, 10, 1);
    snprintf(value, sizeof(value), "%s %%", number);
    text(tft, 190, 166, 1, normal, 7, value);
  } else {
    text(tft, 58, 166, 1, normal, 9, "-");
    text(tft, 190, 166, 1, normal, 7, "-");
  }
  text(tft, 58, 184, 1, normal, 9, audioName(t.audio_state));

  static const char *const kColorNames[8] = {"off",    "red",  "green",   "blue",
                                             "yellow", "cyan", "magenta", "white"};
  text(tft, 190, 184, 1, kWhite, 7, kColorNames[model.rgb_mode & 7]);

  for (int axis = 0; axis < 3; axis++) {
    const int x = 70 + 54 * axis;
    if (t.flags & rc::kFlagImuOk) {
      formatFixed(value, sizeof(value), t.gyro_ddps[axis], 10, 1);
      text(tft, x, 222, 1, normal, 7, value);
      formatFixed(value, sizeof(value), t.accel_mg[axis] / 10, 100, 2);
      text(tft, x, 238, 1, normal, 7, value);
    } else {
      text(tft, x, 222, 1, normal, 7, "-");
      text(tft, x, 238, 1, normal, 7, "-");
    }
  }

  snprintf(value, sizeof(value), "%lu", static_cast<unsigned long>(t.hall_pulses));
  text(tft, 82, 262, 1, normal, 7, value);
  snprintf(value, sizeof(value), "%lu", static_cast<unsigned long>(model.packets_sent));
  text(tft, 160, 262, 1, kWhite, 10, value);

  // The one line that has to be right at a glance.
  if (!fresh) {
    text(tft, 10, 288, 2, kRed, 18, "NO LINK");
  } else if (blocked) {
    text(tft, 10, 288, 2, kRed, 18, "OBSTACLE");
  } else {
    snprintf(value, sizeof(value), "LINK %u%%%s%s", static_cast<unsigned>(t.link_percent),
             model.rotate ? " SPIN" : "", model.horn ? " HORN" : "");
    text(tft, 10, 288, 2, t.link_percent >= 80 ? kGreen : kYellow, 18, value);
  }
}

}  // namespace screen
