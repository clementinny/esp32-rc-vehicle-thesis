// Raw register values -> physical units.
#pragma once

#include <stdint.h>

namespace rc {

inline int16_t bigEndian16(uint8_t high, uint8_t low) {
  return static_cast<int16_t>(static_cast<uint16_t>((high << 8) | low));
}

// MPU6500 at +-8 g: 4096 counts per g.
inline int16_t accelToMilliG(int16_t raw) {
  return static_cast<int16_t>(static_cast<int32_t>(raw) * 1000 / 4096);
}

// MPU6500 at +-500 degrees per second: 65.5 counts per degree per second.
inline int16_t gyroToDeciDps(int16_t raw) {
  return static_cast<int16_t>(static_cast<int32_t>(raw) * 100 / 655);
}

// TH06 (same command set and formulas as the Si7021), in hundredths.
// The two lowest bits are status, not data.
inline int16_t th06TemperatureX100(uint16_t raw) {
  return static_cast<int16_t>((17572 * static_cast<int64_t>(raw & 0xFFFC)) / 65536 - 4685);
}

inline uint16_t th06HumidityX100(uint16_t raw) {
  const int32_t value =
      static_cast<int32_t>((12500 * static_cast<int64_t>(raw & 0xFFFC)) / 65536) - 600;
  if (value < 0) return 0;
  if (value > 10000) return 10000;
  return static_cast<uint16_t>(value);
}

// One magnet on a 65 mm wheel: 204 mm of road for every pulse.
inline uint16_t wheelSpeedMmPerS(uint32_t pulses, uint32_t elapsed_ms, uint32_t wheel_diameter_mm = 65,
                                 uint32_t magnets_per_turn = 1) {
  if (elapsed_ms == 0 || magnets_per_turn == 0) return 0;
  const uint64_t travelled_um = static_cast<uint64_t>(pulses) * wheel_diameter_mm * 355000 / 113;
  const uint64_t speed = travelled_um / magnets_per_turn / elapsed_ms;
  return speed > 65535 ? 65535 : static_cast<uint16_t>(speed);
}

}  // namespace rc
