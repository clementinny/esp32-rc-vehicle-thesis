// The two radio packets. Vehicle and remote compile this same file, so the two
// ends of the link cannot disagree about the layout.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace rc {

constexpr uint16_t kMagic = 0x4352;  // "RC" on the wire
constexpr uint8_t kProtocolVersion = 2;

enum PacketType : uint8_t { kControl = 1, kTelemetry = 2 };

struct __attribute__((packed)) PacketHeader {
  uint16_t magic;
  uint8_t version;
  uint8_t type;
  uint16_t sequence;
};

// Remote -> vehicle, 20 times per second.
struct __attribute__((packed)) ControlPacket {
  PacketHeader header;
  int16_t throttle;  // -255 full reverse .. 255 full forward
  int16_t steering;  // -255 full right .. 255 full left
  uint8_t rotate;    // 1 while the rotate button is held
  uint8_t horn;      // 1 while the horn button is held
  uint8_t rgb_mode;  // 0 (off) .. 7
};

// Vehicle -> remote, 5 times per second.
struct __attribute__((packed)) TelemetryPacket {
  PacketHeader header;
  uint16_t distance_mm;  // or kNoSensor / kOutOfRange, see rc_safety.h
  int16_t gyro_ddps[3];  // tenths of a degree per second
  int16_t accel_mg[3];   // thousandths of g
  uint16_t speed_mm_s;
  uint32_t hall_pulses;
  uint8_t audio_state;
  int16_t temp_c_x100;
  uint16_t humidity_x100;
  uint8_t link_percent;  // control packets that arrived, over the last window
  uint8_t flags;         // TelemetryFlags
};

enum TelemetryFlags : uint8_t {
  kFlagObstacle = 1 << 0,  // forward motion is being held back
  kFlagImuOk = 1 << 1,
  kFlagClimateOk = 1 << 2,
};

static_assert(sizeof(ControlPacket) == 13, "control packet layout changed");
static_assert(sizeof(TelemetryPacket) == 33, "telemetry packet layout changed");

template <typename Packet>
void stamp(Packet &packet, PacketType type, uint16_t sequence) {
  packet.header = {kMagic, kProtocolVersion, type, sequence};
}

template <typename Packet>
bool decode(const uint8_t *data, int length, PacketType type, Packet &out) {
  if (data == nullptr || length != static_cast<int>(sizeof(Packet))) return false;
  Packet packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.header.magic != kMagic || packet.header.version != kProtocolVersion ||
      packet.header.type != type) {
    return false;
  }
  out = packet;
  return true;
}

// ESP-NOW broadcasts reach every receiver on the channel, so a packet has to
// prove what it is and stay in range before it may move a motor.
inline bool decodeControl(const uint8_t *data, int length, ControlPacket &out) {
  ControlPacket packet;
  if (!decode(data, length, kControl, packet)) return false;
  if (packet.throttle < -255 || packet.throttle > 255) return false;
  if (packet.steering < -255 || packet.steering > 255) return false;
  if (packet.rgb_mode > 7) return false;
  out = packet;
  return true;
}

inline bool decodeTelemetry(const uint8_t *data, int length, TelemetryPacket &out) {
  return decode(data, length, kTelemetry, out);
}

}  // namespace rc
