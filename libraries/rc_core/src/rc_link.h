// Link quality from sequence numbers. A broadcast is never acknowledged, so the
// sender cannot know what was lost. The receiver can.
#pragma once

#include <stdint.h>

namespace rc {

class LinkMonitor {
 public:
  // Percentage is refreshed every kWindow expected packets (2 s at 20 Hz).
  static constexpr uint16_t kWindow = 40;

  void onPacket(uint16_t sequence) {
    const uint16_t step = static_cast<uint16_t>(sequence - last_sequence_);
    last_sequence_ = sequence;

    // First packet, restarted remote, or a silence longer than a window.
    if (!started_ || step == 0 || step > kWindow) {
      started_ = true;
      expected_ = 0;
      received_ = 0;
      return;
    }

    expected_ += step;
    received_ += 1;
    if (expected_ >= kWindow) {
      percent_ = static_cast<uint8_t>(received_ * 100u / expected_);
      expected_ = 0;
      received_ = 0;
    }
  }

  void onTimeout() {
    started_ = false;
    percent_ = 0;
  }

  uint8_t percent() const { return percent_; }

 private:
  uint16_t last_sequence_ = 0;
  uint16_t expected_ = 0;
  uint16_t received_ = 0;
  uint8_t percent_ = 0;
  bool started_ = false;
};

}  // namespace rc
