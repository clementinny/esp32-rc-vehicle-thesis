// Tests for libraries/rc_core. They need a C++17 compiler and nothing else:
//   g++ -std=c++17 -Wall -Wextra -Werror -I libraries/rc_core/src tests/test_core.cpp -o test_core && ./test_core
#include <rc_core.h>
#include <stdio.h>

static int checks = 0;
static int failures = 0;

#define CHECK(condition)                                        \
  do {                                                          \
    checks++;                                                   \
    if (!(condition)) {                                         \
      failures++;                                               \
      printf("  FAILED line %d: %s\n", __LINE__, #condition);   \
    }                                                           \
  } while (0)

// The arithmetic of the thesis firmware (tag thesis-v1.0), kept as a reference.
namespace v1 {

long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int joystick(int value, int center) {
  const int delta = value - center;
  if (rc::absInt(delta) < 350) return 0;
  int output = delta > 0 ? map(delta, 350, 4095 - center, 0, 255) : map(delta, -350, -center, 0, -255);
  output = rc::clampInt(output, -255, 255);
  return rc::absInt(output) < 25 ? 0 : output;
}

// Signed duty of the left and right driver channel.
void channels(int throttle, int steering, int &left, int &right) {
  const int real_throttle = steering;
  const int real_steering = -throttle;
  left = map(rc::clampInt(real_throttle + real_steering, -255, 255), -255, 255, -130, 130);
  right = map(rc::clampInt(real_throttle - real_steering, -255, 255), -255, 255, -130, 130);
}

bool obstacle(int raw_mm) {
  int corrected = raw_mm - 40;
  if (corrected < 0) corrected = 0;
  return corrected > 0 && corrected < 50;
}

}  // namespace v1

static rc::DriveInput input(int throttle, int steering = 0, bool rotate = false) {
  rc::DriveInput in;
  in.throttle = throttle;
  in.steering = steering;
  in.rotate_pressed = rotate;
  return in;
}

static void joystickMatchesThesis() {
  const int centers[] = {1700, 1850, 2048, 2200};
  int different = 0;
  for (int center : centers) {
    for (int reading = 0; reading <= 4095; reading++) {
      if (rc::joystickToCommand(reading, center) != v1::joystick(reading, center)) different++;
    }
  }
  CHECK(different == 0);
  CHECK(rc::joystickToCommand(4095, 2048) == 255);
  CHECK(rc::joystickToCommand(0, 2048) == -255);
  CHECK(rc::joystickToCommand(2048 + 349, 2048) == 0);
  CHECK(rc::joystickToCommand(4095, 4000) == 0);  // no travel left on this side
}

static void mixingMatchesThesis() {
  // Every stick position. The old scaling rounded towards one side, so a
  // difference of a single PWM step out of 255 is expected and allowed.
  int different = 0;
  for (int throttle = -255; throttle <= 255; throttle++) {
    for (int steering = -255; steering <= 255; steering++) {
      int old_left, old_right;
      v1::channels(throttle, steering, old_left, old_right);
      const rc::WheelCommand wheels = rc::mix(throttle, steering);
      const int left = -rc::toDuty(wheels.left, 130);  // mounted mirrored
      const int right = rc::toDuty(wheels.right, 130);
      if (rc::absInt(left - old_left) > 1 || rc::absInt(right - old_right) > 1) different++;
    }
  }
  CHECK(different == 0);
}

static void mixingDirections() {
  rc::WheelCommand wheels = rc::mix(200, 0);
  CHECK(wheels.left == 200 && wheels.right == 200);
  wheels = rc::mix(0, 100);
  CHECK(wheels.left == -100 && wheels.right == 100);
  wheels = rc::mix(255, 255);
  CHECK(wheels.left == 0 && wheels.right == 255);
  CHECK(rc::toDuty(255, 130) == 130 && rc::toDuty(-255, 130) == -130);
  CHECK(rc::toDuty(9999, 130) == 130);
  CHECK(!rc::isMoving(rc::mix(25, 0)) && rc::isMoving(rc::mix(26, 0)));
}

static void obstacleRule() {
  // Up to 40 mm raw the thesis firmware computed 0 and took it for "no reading",
  // which let the vehicle push against what it had just stopped for.
  int released_too_early = 0;
  int different_elsewhere = 0;
  for (int raw = 1; raw <= 2000; raw++) {
    const bool now = rc::obstacleClose(rc::bumperDistance(true, true, raw));
    if (now != v1::obstacle(raw)) {
      if (raw <= 40 && now) released_too_early++;
      else different_elsewhere++;
    }
  }
  CHECK(released_too_early == 40);
  CHECK(different_elsewhere == 0);

  CHECK(rc::bumperDistance(false, true, 100) == rc::kNoSensor);
  CHECK(rc::bumperDistance(true, false, 100) == rc::kOutOfRange);
  CHECK(rc::bumperDistance(true, true, 0) == rc::kOutOfRange);
  CHECK(rc::bumperDistance(true, true, 90) == 50);
  CHECK(!rc::obstacleClose(rc::kNoSensor) && !rc::obstacleClose(rc::kOutOfRange));
}

static void obstacleBlocksOnlyForward() {
  rc::DriveController controller;
  controller.onCommand(input(200, 60), 1000);
  rc::DriveOutput out = controller.update(1000, 0);
  CHECK(out.blocked && out.forward);
  CHECK(out.wheels.left == -60 && out.wheels.right == 60);

  controller.onCommand(input(-200), 1050);
  out = controller.update(1050, 0);
  CHECK(!out.blocked && out.reverse);
  CHECK(out.wheels.left == -200 && out.wheels.right == -200);

  // The obstacle can appear between two commands.
  controller.onCommand(input(200), 1100);
  CHECK(controller.update(1110, 300).wheels.left == 200);
  CHECK(controller.update(1120, 30).wheels.left == 0);
}

static void stopsWithoutCommands() {
  rc::DriveController controller;
  rc::DriveOutput out = controller.update(0, rc::kOutOfRange);
  CHECK(!out.link_alive && out.wheels.left == 0 && out.wheels.right == 0);

  controller.onCommand(input(255), 1000);
  out = controller.update(1500, rc::kOutOfRange);
  CHECK(out.link_alive && out.wheels.left == 255);
  out = controller.update(1501, rc::kOutOfRange);
  CHECK(!out.link_alive && out.wheels.left == 0 && out.wheels.right == 0);
  // It stays stopped until a new command arrives.
  CHECK(!controller.update(1502, rc::kOutOfRange).link_alive);
  controller.onCommand(input(100), 2000);
  CHECK(controller.update(2000, rc::kOutOfRange).wheels.left == 100);
}

static void timeoutSurvivesClockWrap() {
  rc::DriveController controller;
  const uint32_t before_wrap = 0xFFFFFFFFu - 99;
  controller.onCommand(input(255), before_wrap);
  CHECK(controller.update(before_wrap + 400, rc::kOutOfRange).link_alive);
  CHECK(!controller.update(before_wrap + 501, rc::kOutOfRange).link_alive);
}

static void rotatesOncePerPress() {
  rc::DriveController controller;
  uint32_t now = 0;
  int rotating_ms = 0;
  for (; now < 3000; now += 10) {  // the button is held all the time
    if (now % 50 == 0) controller.onCommand(input(0, 0, true), now);
    const rc::DriveOutput out = controller.update(now, 0);
    if (out.wheels.right == 180 && out.wheels.left == -180) rotating_ms += 10;
  }
  CHECK(rotating_ms == 900);

  controller.onCommand(input(0, 0, false), now);
  controller.onCommand(input(0, 0, true), now + 50);
  CHECK(controller.update(now + 60, 0).wheels.right == 180);
  // Losing the remote ends the rotation.
  CHECK(controller.update(now + 60 + 501, 0).wheels.right == 0);
}

static void controlPacketIsChecked() {
  rc::ControlPacket sent = {};
  rc::stamp(sent, rc::kControl, 7);
  sent.throttle = -255;
  sent.steering = 255;
  sent.rgb_mode = 7;

  uint8_t bytes[sizeof(sent) + 1] = {};
  memcpy(bytes, &sent, sizeof(sent));
  rc::ControlPacket got = {};
  CHECK(rc::decodeControl(bytes, sizeof(sent), got));
  CHECK(got.throttle == -255 && got.steering == 255 && got.header.sequence == 7);
  CHECK(bytes[0] == 'R' && bytes[1] == 'C');

  CHECK(!rc::decodeControl(bytes, sizeof(sent) - 1, got));
  CHECK(!rc::decodeControl(bytes, sizeof(sent) + 1, got));
  CHECK(!rc::decodeControl(nullptr, sizeof(sent), got));

  // The first four bytes are magic, version and type: any change is refused.
  for (int i = 0; i < 4; i++) {
    bytes[i] ^= 1;
    CHECK(!rc::decodeControl(bytes, sizeof(sent), got));
    bytes[i] ^= 1;
  }

  sent.throttle = 256;
  memcpy(bytes, &sent, sizeof(sent));
  CHECK(!rc::decodeControl(bytes, sizeof(sent), got));
  sent.throttle = 0;
  sent.rgb_mode = 8;
  memcpy(bytes, &sent, sizeof(sent));
  CHECK(!rc::decodeControl(bytes, sizeof(sent), got));
}

static void telemetryRoundTrip() {
  rc::TelemetryPacket sent = {};
  rc::stamp(sent, rc::kTelemetry, 65535);
  sent.temp_c_x100 = -1234;
  sent.hall_pulses = 4000000000u;
  rc::TelemetryPacket got = {};
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&sent);
  CHECK(rc::decodeTelemetry(bytes, sizeof(sent), got));
  CHECK(got.temp_c_x100 == -1234 && got.hall_pulses == 4000000000u);
  rc::ControlPacket control;
  CHECK(!rc::decodeControl(bytes, sizeof(sent), control));
}

static void linkQuality() {
  rc::LinkMonitor link;
  uint16_t sequence = 65500;  // wraps around on the way
  for (int i = 0; i < 200; i++) link.onPacket(sequence++);
  CHECK(link.percent() == 100);
  for (int i = 0; i < 400; i++, sequence++) {
    if (i % 4 != 0) link.onPacket(sequence);
  }
  CHECK(link.percent() >= 73 && link.percent() <= 77);
  link.onTimeout();
  CHECK(link.percent() == 0);
}

static void sensorUnits() {
  CHECK(rc::accelToMilliG(4096) == 1000 && rc::accelToMilliG(-4096) == -1000);
  CHECK(rc::accelToMilliG(-32768) == -8000);
  CHECK(rc::gyroToDeciDps(655) == 100 && rc::gyroToDeciDps(-32768) == -5002);
  CHECK(rc::bigEndian16(0xFF, 0xFE) == -2);

  CHECK(rc::th06TemperatureX100(0x6600) >= 2315 && rc::th06TemperatureX100(0x6600) <= 2317);
  CHECK(rc::th06TemperatureX100(0) == -4685);
  CHECK(rc::th06HumidityX100(0) == 0 && rc::th06HumidityX100(0xFFFF) == 10000);
  CHECK(rc::th06HumidityX100(0x7000) == 4868);

  CHECK(rc::wheelSpeedMmPerS(5, 500) == 2042);  // 10 turns/s of a 204.2 mm wheel
  CHECK(rc::wheelSpeedMmPerS(0, 500) == 0 && rc::wheelSpeedMmPerS(5, 0) == 0);
  CHECK(rc::wheelSpeedMmPerS(1000000, 1) == 65535);
}

static void soundPriority() {
  rc::DriveOutput drive;
  CHECK(rc::selectAudio(drive, true) == rc::kAudioNone);  // no remote, no sound
  drive.link_alive = true;
  CHECK(rc::selectAudio(drive, false) == rc::kAudioNone);
  drive.reverse = true;
  CHECK(rc::selectAudio(drive, false) == rc::kAudioReverse);
  drive.reverse = false;
  drive.forward = true;
  CHECK(rc::selectAudio(drive, false) == rc::kAudioEngine);
  drive.blocked = true;
  CHECK(rc::selectAudio(drive, false) == rc::kAudioStop);
  CHECK(rc::selectAudio(drive, true) == rc::kAudioHorn);
}

struct MemoryReader {
  const uint8_t *data;
  uint32_t length;
  bool readAt(uint32_t offset, uint8_t *buffer, uint32_t count) {
    if (offset > length || count > length - offset) return false;
    memcpy(buffer, data + offset, count);
    return true;
  }
  uint32_t size() { return length; }
};

static bool parse(const uint8_t *data, uint32_t length, rc::WavInfo &info) {
  MemoryReader reader{data, length};
  return rc::parseWav(reader, info);
}

static void wavFiles() {
  const uint8_t good[] = {
      'R', 'I', 'F', 'F', 52, 0, 0, 0, 'W', 'A', 'V', 'E',
      'L', 'I', 'S', 'T', 3, 0, 0, 0, 1, 2, 3, 0,  // odd size, one byte of padding
      'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 1, 0, 0x80, 0x3E, 0, 0, 0, 0x7D, 0, 0, 2, 0, 16, 0,
      'd', 'a', 't', 'a', 4, 0, 0, 0, 1, 2, 3, 4};
  rc::WavInfo info;
  CHECK(parse(good, sizeof(good), info));
  CHECK(info.sample_rate == 16000 && info.channels == 1 && info.bits_per_sample == 16);
  CHECK(info.data_offset == sizeof(good) - 4 && info.data_size == 4);

  uint8_t bad[sizeof(good)];
  memcpy(bad, good, sizeof(good));
  bad[sizeof(good) - 8] = 0xFF;  // more samples promised than the file holds
  CHECK(parse(bad, sizeof(bad), info) && info.data_size == 4);

  // No truncated file may be accepted or read past its end.
  for (uint32_t length = 0; length < sizeof(good) - 3; length++) CHECK(!parse(good, length, info));

  // A damaged byte may be refused, but never lead outside the file.
  int outside = 0;
  for (uint32_t i = 0; i < sizeof(good); i++) {
    for (int value = 0; value < 256; value += 5) {
      memcpy(bad, good, sizeof(good));
      bad[i] = static_cast<uint8_t>(value);
      rc::WavInfo damaged;
      if (parse(bad, sizeof(bad), damaged) && damaged.data_offset + damaged.data_size > sizeof(bad)) {
        outside++;
      }
    }
  }
  CHECK(outside == 0);
}

int main() {
  struct {
    const char *name;
    void (*run)();
  } const tests[] = {
      {"joystick curve is the one from the thesis", joystickMatchesThesis},
      {"wheel mixing is the one from the thesis", mixingMatchesThesis},
      {"mixing directions and limits", mixingDirections},
      {"obstacle rule, also at contact", obstacleRule},
      {"obstacle blocks forward motion only", obstacleBlocksOnlyForward},
      {"stops 500 ms after the last command", stopsWithoutCommands},
      {"timeout survives the clock wrap", timeoutSurvivesClockWrap},
      {"one press, one rotation", rotatesOncePerPress},
      {"control packets are checked", controlPacketIsChecked},
      {"telemetry round trip", telemetryRoundTrip},
      {"link quality", linkQuality},
      {"sensor units", sensorUnits},
      {"sound priority", soundPriority},
      {"WAV files, damaged ones included", wavFiles},
  };

  int count = 0;
  for (const auto &test : tests) {
    const int before = failures;
    test.run();
    printf("%s  %s\n", failures == before ? "ok    " : "FAILED", test.name);
    count++;
  }
  printf("%d tests, %d checks, %d failures\n", count, checks, failures);
  return failures == 0 ? 0 : 1;
}
