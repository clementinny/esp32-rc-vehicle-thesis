// Which sound to play, and how to find the samples in a WAV file.
#pragma once

#include <stdint.h>
#include <string.h>

#include "rc_safety.h"

namespace rc {

enum AudioMode : uint8_t {
  kAudioNone = 0,
  kAudioEngine = 1,
  kAudioReverse = 2,
  kAudioHorn = 3,
  kAudioStop = 4,
};

inline AudioMode selectAudio(const DriveOutput &drive, bool horn_pressed) {
  if (!drive.link_alive) return kAudioNone;
  if (horn_pressed) return kAudioHorn;
  if (drive.blocked) return kAudioStop;
  if (drive.forward) return kAudioEngine;
  if (drive.reverse) return kAudioReverse;
  return kAudioNone;
}

struct WavInfo {
  uint16_t channels = 0;
  uint32_t sample_rate = 0;
  uint16_t bits_per_sample = 0;
  uint32_t data_offset = 0;
  uint32_t data_size = 0;
};

inline uint32_t littleEndian(const uint8_t *bytes, int count) {
  uint32_t value = 0;
  for (int i = 0; i < count; i++) value |= static_cast<uint32_t>(bytes[i]) << (8 * i);
  return value;
}

// Reader needs:  bool readAt(uint32_t offset, uint8_t *buffer, uint32_t length)
//                uint32_t size()
// Accepts 16-bit PCM, mono or stereo. Every size in the header is checked
// against the file, because a card can hold anything.
template <typename Reader>
bool parseWav(Reader &reader, WavInfo &out) {
  uint8_t head[12];
  if (!reader.readAt(0, head, sizeof(head))) return false;
  if (memcmp(head, "RIFF", 4) != 0 || memcmp(head + 8, "WAVE", 4) != 0) return false;

  const uint32_t file_size = reader.size();
  uint32_t offset = sizeof(head);
  bool format_found = false;
  WavInfo info;

  while (offset <= file_size && file_size - offset >= 8) {
    uint8_t chunk[8];
    if (!reader.readAt(offset, chunk, sizeof(chunk))) return false;
    const uint32_t chunk_size = littleEndian(chunk + 4, 4);
    const uint32_t body = offset + 8;
    const uint32_t available = file_size - body;

    if (memcmp(chunk, "data", 4) == 0) {
      if (!format_found) return false;
      info.data_offset = body;
      info.data_size = chunk_size < available ? chunk_size : available;
      out = info;
      return info.data_size > 0;
    }

    if (chunk_size > available) return false;

    if (memcmp(chunk, "fmt ", 4) == 0) {
      uint8_t format[16];
      if (chunk_size < sizeof(format) || !reader.readAt(body, format, sizeof(format))) return false;
      info.channels = static_cast<uint16_t>(littleEndian(format + 2, 2));
      info.sample_rate = littleEndian(format + 4, 4);
      info.bits_per_sample = static_cast<uint16_t>(littleEndian(format + 14, 2));
      const bool pcm = littleEndian(format, 2) == 1;
      const bool supported = info.bits_per_sample == 16 && (info.channels == 1 || info.channels == 2) &&
                             info.sample_rate >= 8000 && info.sample_rate <= 48000;
      if (!pcm || !supported) return false;
      format_found = true;
    }

    // Chunks are aligned to two bytes.
    const uint32_t padded = chunk_size + (chunk_size & 1);
    if (padded > available) return false;
    offset = body + padded;
  }
  return false;
}

}  // namespace rc
