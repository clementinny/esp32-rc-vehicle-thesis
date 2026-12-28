// RC vehicle, ESP32-S3-CAM.
//
//   control task  every 10 ms    the only code that moves the motors
//   sensor task   every 5 ms     owns the I2C bus, sends the telemetry
//   audio task                   SD card -> I2S
//   loop()                       camera over HTTP
//
// The tasks are separate so that a slow one cannot delay a stop. A video client
// that disappears in the middle of a frame blocks loop() for seconds, and the
// motors still have to switch off after 500 ms without a command.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <freertos/queue.h>
#include <rc_core.h>

#include <atomic>

#include "audio.h"
#include "camera.h"
#include "config.h"
#include "outputs.h"
#include "sensors.h"

struct ReceivedControl {
  rc::ControlPacket packet;
  uint8_t sender[ESP_NOW_ETH_ALEN];
};

static QueueHandle_t control_queue = nullptr;  // holds one item: the newest command
static std::atomic<uint8_t> link_percent{0};
static std::atomic<bool> obstacle_blocked{false};

// Where telemetry goes: the remote that sent the last command. Shared by the
// control and the sensor task.
static portMUX_TYPE remote_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t remote_address[ESP_NOW_ETH_ALEN];
static std::atomic<bool> remote_known{false};

// Runs in the Wi-Fi task: check, hand over, return.
static void onRadioReceive(const esp_now_recv_info_t *info, const uint8_t *data, int length) {
  ReceivedControl received;
  if (!rc::decodeControl(data, length, received.packet)) return;
  memcpy(received.sender, info->src_addr, sizeof(received.sender));
  xQueueOverwrite(control_queue, &received);
}

static void rememberRemote(const uint8_t *address) {
  if (remote_known && memcmp(remote_address, address, ESP_NOW_ETH_ALEN) == 0) return;

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, address, ESP_NOW_ETH_ALEN);
  peer.channel = kRadioChannel;
  if (!esp_now_is_peer_exist(address) && esp_now_add_peer(&peer) != ESP_OK) return;

  portENTER_CRITICAL(&remote_lock);
  memcpy(remote_address, address, ESP_NOW_ETH_ALEN);
  portEXIT_CRITICAL(&remote_lock);
  remote_known = true;
}

static void controlTask(void *) {
  rc::DriveController controller;
  rc::LinkMonitor link;
  rc::ControlPacket command = {};

  for (;;) {
    ReceivedControl received;
    if (xQueueReceive(control_queue, &received, pdMS_TO_TICKS(kControlPeriodMs)) == pdTRUE) {
      rememberRemote(received.sender);
      command = received.packet;
      link.onPacket(command.header.sequence);
      rc::DriveInput input;
      input.throttle = command.throttle;
      input.steering = command.steering;
      input.rotate_pressed = command.rotate == 1;
      controller.onCommand(input, millis());
    }

    const rc::DriveOutput drive = controller.update(millis(), sensorsDistance());
    outputsWrite(drive.wheels, command.rgb_mode);
    audioRequest(rc::selectAudio(drive, command.horn == 1));

    if (!drive.link_alive) link.onTimeout();
    link_percent = link.percent();
    obstacle_blocked = drive.blocked;
  }
}

static void sensorTask(void *) {
  uint16_t sequence = 0;
  uint32_t last_telemetry = 0;

  for (;;) {
    sensorsPoll(millis());

    if (remote_known && millis() - last_telemetry >= kTelemetryPeriodMs) {
      last_telemetry = millis();
      rc::TelemetryPacket packet = {};
      rc::stamp(packet, rc::kTelemetry, sequence++);
      sensorsFill(packet);
      packet.audio_state = audioPlaying();
      packet.link_percent = link_percent;
      if (obstacle_blocked) packet.flags |= rc::kFlagObstacle;

      uint8_t address[ESP_NOW_ETH_ALEN];
      portENTER_CRITICAL(&remote_lock);
      memcpy(address, remote_address, sizeof(address));
      portEXIT_CRITICAL(&remote_lock);
      esp_now_send(address, reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void setup() {
  outputsBegin();  // first of all: motors off
  Serial.begin(115200);
  delay(1000);

  sensorsBegin();
  audioBegin();

  control_queue = xQueueCreate(1, sizeof(ReceivedControl));
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(kApSsid, kApPassword, kRadioChannel);

  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, 5, nullptr, 1);
  xTaskCreatePinnedToCore(sensorTask, "sensors", 6144, nullptr, 3, nullptr, 1);

  if (esp_now_init() != ESP_OK || esp_now_register_recv_cb(onRadioReceive) != ESP_OK) {
    Serial.println("radio: ESP-NOW failed, the vehicle cannot be driven");
  }
  if (!cameraBegin()) Serial.println("camera: not found, driving without video");
}

void loop() {
  cameraServe();
  delay(5);
}
