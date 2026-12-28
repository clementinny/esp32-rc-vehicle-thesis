// Joystick shaping and differential drive.
#pragma once

namespace rc {

constexpr int kFullScale = 255;
constexpr int kMovingThreshold = 25;

inline int clampInt(int value, int low, int high) {
  return value < low ? low : (value > high ? high : value);
}

inline int absInt(int value) { return value < 0 ? -value : value; }

// 12-bit ADC reading -> -255..255, measured from the calibrated rest position.
// The dead zone hides the noise and the spring play of the stick.
inline int joystickToCommand(int reading, int center, int adc_max = 4095, int dead_zone = 350,
                             int min_output = 25) {
  const int delta = reading - center;
  if (absInt(delta) < dead_zone) return 0;

  const int travel = (delta > 0 ? adc_max - center : center) - dead_zone;
  if (travel <= 0) return 0;

  int output = (absInt(delta) - dead_zone) * kFullScale / travel;
  output = clampInt(output, 0, kFullScale);
  if (output < min_output) return 0;
  return delta > 0 ? output : -output;
}

struct WheelCommand {
  int left;   // -255..255, positive moves the vehicle forward
  int right;  // -255..255, positive moves the vehicle forward
};

// Positive turn is to the left: the right wheel speeds up, the left slows down.
inline WheelCommand mix(int forward, int turn) {
  return {clampInt(forward - turn, -kFullScale, kFullScale),
          clampInt(forward + turn, -kFullScale, kFullScale)};
}

inline bool isMoving(const WheelCommand &wheels) {
  return absInt(wheels.left) > kMovingThreshold || absInt(wheels.right) > kMovingThreshold;
}

// max_duty keeps the average motor voltage below its rating.
inline int toDuty(int command, int max_duty) {
  return clampInt(command, -kFullScale, kFullScale) * max_duty / kFullScale;
}

}  // namespace rc
