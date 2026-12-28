#include "outputs.h"

#include <Arduino.h>

#include "config.h"

namespace {

void setBit(uint8_t &state, ShiftBit bit, bool on) {
  if (on) {
    state |= static_cast<uint8_t>(1u << bit);
  } else {
    state &= static_cast<uint8_t>(~(1u << bit));
  }
}

void writeShiftRegister(uint8_t state) {
  digitalWrite(kPinShiftLatch, LOW);
  shiftOut(kPinShiftData, kPinShiftClock, MSBFIRST, state);
  digitalWrite(kPinShiftLatch, HIGH);
}

}  // namespace

void outputsBegin() {
  pinMode(kPinShiftData, OUTPUT);
  pinMode(kPinShiftClock, OUTPUT);
  pinMode(kPinShiftLatch, OUTPUT);
  pinMode(kPinRgbBlue, OUTPUT);
  writeShiftRegister(0);

  ledcAttachChannel(kPinPwmLeft, kPwmFrequency, kPwmBits, kPwmChannelLeft);
  ledcAttachChannel(kPinPwmRight, kPwmFrequency, kPwmBits, kPwmChannelRight);
  outputsWrite({0, 0}, 0);
}

void outputsWrite(const rc::WheelCommand &wheels, uint8_t rgb_mode) {
  static uint8_t written = 0;

  int left = rc::toDuty(wheels.left, kMaxDuty);
  const int right = rc::toDuty(wheels.right, kMaxDuty);
  if (kLeftMotorInverted) left = -left;

  uint8_t state = 0;
  setBit(state, kBitLeftIn1, left > 0);
  setBit(state, kBitLeftIn2, left < 0);
  setBit(state, kBitRightIn1, right > 0);
  setBit(state, kBitRightIn2, right < 0);

  const bool moving = rc::isMoving(wheels);
  setBit(state, kBitHeadlights, moving);
  setBit(state, kBitTaillights, !moving);

  // Mode -> red, green, blue: off, R, G, B, yellow, cyan, magenta, white.
  static constexpr uint8_t kColors[8] = {0b000, 0b100, 0b010, 0b001, 0b110, 0b011, 0b101, 0b111};
  const uint8_t color = kColors[rgb_mode & 7];
  setBit(state, kBitRgbRed, ((color & 0b100) != 0) == kRgbActiveHigh);
  setBit(state, kBitRgbGreen, ((color & 0b010) != 0) == kRgbActiveHigh);
  digitalWrite(kPinRgbBlue, ((color & 0b001) != 0) == kRgbActiveHigh ? HIGH : LOW);

  if (state != written) {
    writeShiftRegister(state);
    written = state;
  }
  ledcWrite(kPinPwmLeft, rc::absInt(left));
  ledcWrite(kPinPwmRight, rc::absInt(right));
}
