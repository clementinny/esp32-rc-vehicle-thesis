// Draws the remote's telemetry screen on a PC, with the firmware's own code
// (remote_esp32_wroom/screen.h), and writes it as a PPM image.
//
//   g++ -std=c++17 -I libraries/rc_core/src -I remote_esp32_wroom
//       -I <Arduino libraries>/TFT_eSPI/Fonts tools/render_screen.cpp -o render_screen
//   ./render_screen driving > driving.ppm      (or: obstacle, nolink)
//
// tools/screens.py puts the images side by side for the README.
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PROGMEM
#include "glcdfont.c"
#include "screen.h"

#ifndef SCENE
#define SCENE ""
#endif

struct Canvas {
  static constexpr int kWidth = 240;
  static constexpr int kHeight = 320;
  uint16_t pixels[kWidth * kHeight];
  int cursor_x = 0, cursor_y = 0, size = 1;
  uint16_t ink = 0xFFFF, paper = 0;

  void fillRect(int x, int y, int w, int h, uint16_t color) {
    for (int row = y; row < y + h; row++) {
      for (int column = x; column < x + w; column++) {
        if (row >= 0 && row < kHeight && column >= 0 && column < kWidth) pixels[row * kWidth + column] = color;
      }
    }
  }
  void fillScreen(uint16_t color) { fillRect(0, 0, kWidth, kHeight, color); }
  void drawRect(int x, int y, int w, int h, uint16_t color) {
    fillRect(x, y, w, 1, color);
    fillRect(x, y + h - 1, w, 1, color);
    fillRect(x, y, 1, h, color);
    fillRect(x + w - 1, y, 1, h, color);
  }
  void setTextSize(int value) { size = value; }
  void setTextColor(uint16_t text, uint16_t background) { ink = text; paper = background; }
  void setCursor(int x, int y) { cursor_x = x; cursor_y = y; }
  void print(const char *text) {
    for (; *text != 0; text++, cursor_x += 6 * size) {
      for (int column = 0; column < 6; column++) {
        const uint8_t bits = column < 5 ? font[static_cast<uint8_t>(*text) * 5 + column] : 0;
        for (int row = 0; row < 8; row++) {
          fillRect(cursor_x + column * size, cursor_y + row * size, size, size, (bits >> row) & 1 ? ink : paper);
        }
      }
    }
  }
};

int main(int argc, char **argv) {
  static Canvas canvas;
  const char *scene = argc > 1 ? argv[1] : SCENE;

  screen::Model model = {};
  rc::TelemetryPacket &t = model.telemetry;
  t.distance_mm = 843;
  t.speed_mm_s = 1021;
  t.hall_pulses = 412;
  t.audio_state = rc::kAudioEngine;
  t.temp_c_x100 = 2340;
  t.humidity_x100 = 4560;
  t.link_percent = 98;
  t.flags = rc::kFlagImuOk | rc::kFlagClimateOk;
  const int16_t gyro[3] = {-12, 8, 316};
  const int16_t accel[3] = {120, -40, 990};
  memcpy(t.gyro_ddps, gyro, sizeof(gyro));
  memcpy(t.accel_mg, accel, sizeof(accel));
  model.telemetry_fresh = true;
  model.throttle = 176;
  model.steering = 58;
  model.rgb_mode = 5;
  model.packets_sent = 5310;

  if (strcmp(scene, "obstacle") == 0) {
    t.distance_mm = 0;
    t.speed_mm_s = 0;
    t.audio_state = rc::kAudioStop;
    t.flags |= rc::kFlagObstacle;
    const int16_t still[3] = {0, 0, 0};
    memcpy(t.gyro_ddps, still, sizeof(still));
    model.steering = 0;
  } else if (strcmp(scene, "nolink") == 0) {
    model.telemetry_fresh = false;
  }

  screen::drawFrame(canvas);
  screen::drawValues(canvas, model);

  printf("P6\n%d %d\n255\n", Canvas::kWidth, Canvas::kHeight);
  static uint8_t row[Canvas::kWidth * 3];
  for (int y = 0; y < Canvas::kHeight; y++) {
    for (int x = 0; x < Canvas::kWidth; x++) {
      const uint16_t p = canvas.pixels[y * Canvas::kWidth + x];
      row[3 * x] = static_cast<uint8_t>((p >> 11) * 255 / 31);
      row[3 * x + 1] = static_cast<uint8_t>(((p >> 5) & 63) * 255 / 63);
      row[3 * x + 2] = static_cast<uint8_t>((p & 31) * 255 / 31);
    }
    fwrite(row, 1, sizeof(row), stdout);
  }
  return 0;
}
