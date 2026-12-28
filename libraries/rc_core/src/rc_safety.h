// The rules that decide whether the vehicle is allowed to move.
// Times are uint32_t milliseconds; subtraction keeps working when millis()
// wraps around after 49.7 days.
#pragma once

#include <stdint.h>

#include "rc_drive.h"

namespace rc {

constexpr uint16_t kNoSensor = 65535;
constexpr uint16_t kOutOfRange = 65534;

// Raw VL53L0X reading -> distance from the bumper. The sensor sits behind the
// bumper, so contact already reads about 40 mm and is reported here as 0.
inline uint16_t bumperDistance(bool sensor_ok, bool in_range, uint16_t raw_mm, int offset_mm = 40) {
  if (!sensor_ok) return kNoSensor;
  if (!in_range || raw_mm == 0) return kOutOfRange;
  const int corrected = static_cast<int>(raw_mm) - offset_mm;
  return corrected < 0 ? 0 : static_cast<uint16_t>(corrected);
}

// 0 mm is the closest obstacle there is, not a missing reading.
inline bool obstacleClose(uint16_t distance_mm, uint16_t stop_mm = 50) {
  if (distance_mm == kNoSensor || distance_mm == kOutOfRange) return false;
  return distance_mm < stop_mm;
}

struct DriveInput {
  int throttle = 0;
  int steering = 0;
  bool rotate_pressed = false;
};

struct DriveOutput {
  WheelCommand wheels = {0, 0};
  bool link_alive = false;
  bool blocked = false;   // an obstacle is holding back forward motion
  bool forward = false;   // what the driver asks for, before the obstacle rule
  bool reverse = false;
};

// Turns the last command from the remote into wheel commands. Called at a fixed
// rate, also when nothing arrives: that is what makes the timeout work.
class DriveController {
 public:
  static constexpr uint32_t kLinkTimeoutMs = 500;
  static constexpr uint32_t kRotateMs = 900;
  static constexpr int kRotatePower = 180;

  void onCommand(const DriveInput &input, uint32_t now_ms) {
    // One press gives one spin, however long the button is held.
    if (input.rotate_pressed && !input_.rotate_pressed) {
      rotating_ = true;
      rotate_start_ms_ = now_ms;
    }
    input_ = input;
    last_command_ms_ = now_ms;
    has_command_ = true;
  }

  DriveOutput update(uint32_t now_ms, uint16_t distance_mm) {
    DriveOutput out;

    if (!has_command_ || now_ms - last_command_ms_ > kLinkTimeoutMs) {
      has_command_ = false;
      rotating_ = false;
      input_ = DriveInput();
      return out;
    }

    out.link_alive = true;
    out.forward = input_.throttle > kMovingThreshold;
    out.reverse = input_.throttle < -kMovingThreshold;
    out.blocked = out.forward && obstacleClose(distance_mm);

    if (rotating_ && now_ms - rotate_start_ms_ >= kRotateMs) rotating_ = false;

    if (rotating_) {
      out.wheels = mix(0, kRotatePower);
    } else {
      // Steering and reverse stay available, so the driver can get away.
      out.wheels = mix(out.blocked ? 0 : input_.throttle, input_.steering);
    }
    return out;
  }

 private:
  DriveInput input_;
  uint32_t last_command_ms_ = 0;
  uint32_t rotate_start_ms_ = 0;
  bool has_command_ = false;
  bool rotating_ = false;
};

}  // namespace rc
