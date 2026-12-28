#include "audio.h"

#include <Arduino.h>
#include <FS.h>
#include <SD_MMC.h>
#include <driver/i2s.h>

#include <atomic>

#include "config.h"

namespace {

constexpr i2s_port_t kPort = I2S_NUM_0;
constexpr size_t kBlockBytes = 2048;

std::atomic<rc::AudioMode> requested{rc::kAudioNone};
std::atomic<rc::AudioMode> playing{rc::kAudioNone};

struct FileReader {
  File &file;
  bool readAt(uint32_t offset, uint8_t *buffer, uint32_t length) {
    return file.seek(offset) && file.read(buffer, length) == length;
  }
  uint32_t size() { return file.size(); }
};

const char *pathFor(rc::AudioMode mode) {
  switch (mode) {
    case rc::kAudioEngine: return "/engine.wav";
    case rc::kAudioReverse: return "/reverse.wav";
    case rc::kAudioHorn: return "/horn.wav";
    case rc::kAudioStop: return "/stop.wav";
    default: return nullptr;
  }
}

// The horn and the warning are played to the end; engine sounds stop at once.
bool playsToEnd(rc::AudioMode mode) { return mode == rc::kAudioHorn || mode == rc::kAudioStop; }

void play(rc::AudioMode mode) {
  static uint8_t input[kBlockBytes];
  static int16_t output[kBlockBytes];  // mono doubles in size: two channels

  File file = SD_MMC.open(pathFor(mode), "r");
  if (!file) return;

  FileReader reader{file};
  rc::WavInfo wav;
  if (!rc::parseWav(reader, wav) || !file.seek(wav.data_offset)) return;

  playing = mode;
  i2s_set_sample_rates(kPort, wav.sample_rate);

  uint32_t remaining = wav.data_size;
  while (remaining > 1) {
    if (!playsToEnd(mode) && requested != mode) break;

    const size_t wanted = remaining < kBlockBytes ? remaining : kBlockBytes;
    const size_t got = file.read(input, wanted);
    if (got < 2) break;
    remaining -= got;

    size_t samples = 0;
    for (size_t i = 0; i + 1 < got; i += 2) {
      const int16_t sample = static_cast<int16_t>(rc::littleEndian(input + i, 2)) / 2;  // half volume
      output[samples++] = sample;
      if (wav.channels == 1) output[samples++] = sample;
    }
    size_t written = 0;
    i2s_write(kPort, output, samples * sizeof(int16_t), &written, portMAX_DELAY);
  }
  playing = rc::kAudioNone;
}

void audioTask(void *) {
  for (;;) {
    const rc::AudioMode mode = requested;
    if (mode != rc::kAudioNone) play(mode);
    vTaskDelay(pdMS_TO_TICKS(mode == rc::kAudioNone ? 20 : 5));
  }
}

}  // namespace

void audioBegin() {
  SD_MMC.setPins(kPinSdClock, kPinSdCommand, kPinSdData0);
  if (!SD_MMC.begin("/sdcard", true)) {
    Serial.println("audio: no SD card, sounds are off");
    return;
  }

  i2s_config_t config = {};
  config.mode = static_cast<i2s_mode_t>(I2S_MODE_MASTER | I2S_MODE_TX);
  config.sample_rate = 16000;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  config.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  config.dma_desc_num = 8;
  config.dma_frame_num = 512;
  config.tx_desc_auto_clear = true;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = kPinI2sClock;
  pins.ws_io_num = kPinI2sWordSelect;
  pins.data_out_num = kPinI2sData;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  if (i2s_driver_install(kPort, &config, 0, nullptr) != ESP_OK || i2s_set_pin(kPort, &pins) != ESP_OK) {
    Serial.println("audio: I2S failed, sounds are off");
    return;
  }
  i2s_zero_dma_buffer(kPort);
  xTaskCreatePinnedToCore(audioTask, "audio", 8192, nullptr, 1, nullptr, 0);
}

void audioRequest(rc::AudioMode mode) { requested = mode; }

rc::AudioMode audioPlaying() { return playing; }
