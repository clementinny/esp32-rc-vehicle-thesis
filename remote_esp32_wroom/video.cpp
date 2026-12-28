#include "video.h"

#include <Arduino.h>
#include <HTTPClient.h>
#include <TJpg_Decoder.h>
#include <WiFi.h>

#include "config.h"

namespace {

TFT_eSPI *tft = nullptr;
uint8_t *frame_buffer = nullptr;

bool drawBlock(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *pixels) {
  if (y >= tft->height()) return false;
  tft->pushImage(x, y, w, h, pixels);
  return true;
}

void message(const char *text) {
  tft->setTextSize(2);
  tft->setTextColor(TFT_RED, TFT_BLACK);
  tft->setCursor(10, 10);
  tft->print(text);
}

bool connected() {
  static uint32_t last_attempt = 0;
  if (WiFi.status() == WL_CONNECTED) return true;
  if (last_attempt == 0 || millis() - last_attempt >= kReconnectPeriodMs) {
    last_attempt = millis();
    // Naming the channel keeps the radio where ESP-NOW needs it.
    WiFi.begin(kApSsid, kApPassword, kRadioChannel);
  }
  return false;
}

}  // namespace

void videoBegin(TFT_eSPI &display) {
  tft = &display;
  frame_buffer = static_cast<uint8_t *>(malloc(kMaxFrameBytes));
  TJpgDec.setSwapBytes(true);
  TJpgDec.setJpgScale(1);
  TJpgDec.setCallback(drawBlock);
}

void videoDrawFrame() {
  static uint32_t last_frame = 0;
  if (millis() - last_frame < kFramePeriodMs) return;
  last_frame = millis();

  if (frame_buffer == nullptr) return message("NO MEMORY ");
  if (!connected()) return message("WIFI...   ");

  HTTPClient http;
  http.setConnectTimeout(kHttpTimeoutMs);
  http.setTimeout(kHttpTimeoutMs);
  if (!http.begin(kFrameUrl)) return message("NO VIDEO  ");

  const int status = http.GET();
  const int size = http.getSize();
  if (status == HTTP_CODE_OK && size > 0 && size <= kMaxFrameBytes) {
    const size_t received = http.getStreamPtr()->readBytes(frame_buffer, size);
    if (received == static_cast<size_t>(size)) TJpgDec.drawJpg(0, 0, frame_buffer, size);
  } else {
    message("NO VIDEO  ");
  }
  http.end();
}
