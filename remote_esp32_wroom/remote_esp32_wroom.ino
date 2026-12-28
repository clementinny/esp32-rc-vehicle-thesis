// Remote control, ESP32-WROOM-32U.
//
//   control task  every 50 ms    sticks and buttons -> ESP-NOW
//   loop()                       display: telemetry, or live video over HTTP
//
// Fetching a frame can take longer than the 500 ms after which the vehicle
// stops by itself, so the commands do not wait for the video.

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/queue.h>
#include <rc_core.h>

#include <atomic>

#include "config.h"
#include "screen.h"
#include "video.h"

static TFT_eSPI tft;
static const uint8_t kBroadcast[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct Sent {
  rc::ControlPacket packet;
  uint32_t count;
};

static QueueHandle_t telemetry_queue = nullptr;  // newest telemetry, Wi-Fi task -> loop()
static QueueHandle_t sent_queue = nullptr;       // newest command, control task -> loop()
static std::atomic<bool> show_video{false};

static int center_throttle = 2048;
static int center_steering = 2048;

class Button {
 public:
  explicit Button(uint8_t pin) : pin_(pin) {}
  void begin() { pinMode(pin_, INPUT_PULLUP); }
  bool held() const { return digitalRead(pin_) == LOW; }

  // True once for every press.
  bool pressed() {
    const bool down = held();
    const bool edge = down && !was_down_ && millis() - last_press_ > kDebounceMs;
    if (edge) last_press_ = millis();
    was_down_ = down;
    return edge;
  }

 private:
  uint8_t pin_;
  bool was_down_ = false;
  uint32_t last_press_ = 0;
};

static Button rotate_button(kPinRotate);
static Button horn_button(kPinHorn);
static Button rgb_button(kPinRgb);
static Button tab_button(kPinTab);

static void notice(uint16_t color, const char *line1, const char *line2 = "", const char *line3 = "") {
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  screen::text(tft, 20, 80, 2, color, 0, line1);
  screen::text(tft, 20, 110, 2, color, 0, line2);
  screen::text(tft, 20, 140, 2, color, 0, line3);
}

static int readAverage(uint8_t pin, int samples, uint32_t pause_us) {
  uint32_t sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(pause_us);
  }
  return sum / samples;
}

static void calibrateSticks() {
  notice(TFT_YELLOW, "Calibrating", "Do not touch", "the sticks");
  delay(2000);
  center_throttle = readAverage(kPinThrottle, 200, 2500);
  center_steering = readAverage(kPinSteering, 200, 2500);
}

static void onRadioReceive(const esp_now_recv_info_t *, const uint8_t *data, int length) {
  rc::TelemetryPacket packet;
  if (rc::decodeTelemetry(data, length, packet)) xQueueOverwrite(telemetry_queue, &packet);
}

static void controlTask(void *) {
  Sent sent = {};
  uint8_t rgb_mode = 0;
  TickType_t wake = xTaskGetTickCount();

  for (;;) {
    if (rgb_button.pressed()) rgb_mode = (rgb_mode + 1) & 7;
    if (tab_button.pressed()) show_video = !show_video;

    rc::ControlPacket &packet = sent.packet;
    rc::stamp(packet, rc::kControl, static_cast<uint16_t>(sent.count));
    // The throttle stick is mounted upside down.
    packet.throttle = -rc::joystickToCommand(readAverage(kPinThrottle, 10, 300), center_throttle);
    packet.steering = rc::joystickToCommand(readAverage(kPinSteering, 10, 300), center_steering);
    packet.rotate = rotate_button.held();
    packet.horn = horn_button.held();
    packet.rgb_mode = rgb_mode;

    esp_now_send(kBroadcast, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    sent.count++;
    xQueueOverwrite(sent_queue, &sent);

    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kSendPeriodMs));
  }
}

static bool radioBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(kApSsid, kApPassword, kRadioChannel);
  const uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 5000) delay(100);
  if (WiFi.status() != WL_CONNECTED) esp_wifi_set_channel(kRadioChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK || esp_now_register_recv_cb(onRadioReceive) != ESP_OK) return false;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, sizeof(kBroadcast));
  peer.channel = kRadioChannel;
  return esp_now_add_peer(&peer) == ESP_OK;
}

void setup() {
  Serial.begin(115200);
  tft.init();

  rotate_button.begin();
  horn_button.begin();
  rgb_button.begin();
  tab_button.begin();
  analogReadResolution(12);
  analogSetPinAttenuation(kPinThrottle, ADC_11db);
  analogSetPinAttenuation(kPinSteering, ADC_11db);
  calibrateSticks();

  telemetry_queue = xQueueCreate(1, sizeof(rc::TelemetryPacket));
  sent_queue = xQueueCreate(1, sizeof(Sent));

  notice(TFT_YELLOW, "Connecting", "to the vehicle");
  if (!radioBegin()) {
    notice(TFT_RED, "Radio failed", "Restart the", "remote");
    for (;;) delay(1000);
  }

  videoBegin(tft);
  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1);
}

void loop() {
  static screen::Model model = {};
  static uint32_t last_telemetry = 0;
  static uint32_t last_draw = 0;
  static int shown = -1;

  if (xQueueReceive(telemetry_queue, &model.telemetry, 0) == pdTRUE) last_telemetry = millis();

  const bool video = show_video;
  if (shown != video) {
    shown = video;
    tft.setRotation(video ? 1 : 0);
    if (video) {
      tft.fillScreen(TFT_BLACK);
    } else {
      screen::drawFrame(tft);
    }
  }

  if (video) {
    videoDrawFrame();
  } else if (millis() - last_draw >= kDisplayPeriodMs) {
    last_draw = millis();
    Sent sent;
    if (xQueuePeek(sent_queue, &sent, 0) == pdTRUE) {
      model.throttle = sent.packet.throttle;
      model.steering = sent.packet.steering;
      model.rotate = sent.packet.rotate;
      model.horn = sent.packet.horn;
      model.rgb_mode = sent.packet.rgb_mode;
      model.packets_sent = sent.count;
    }
    model.telemetry_fresh = last_telemetry != 0 && millis() - last_telemetry < kTelemetryTimeoutMs;
    screen::drawValues(tft, model);
  }
  delay(2);
}
