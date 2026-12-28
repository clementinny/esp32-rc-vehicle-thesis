#include "sensors.h"

#include <Adafruit_VL53L0X.h>
#include <Arduino.h>
#include <Wire.h>

#include <atomic>

#include "config.h"

namespace {

Adafruit_VL53L0X distance_sensor;
bool distance_ok = false;
bool imu_ok = false;
bool climate_ok = false;
bool climate_valid = false;
uint8_t imu_address = 0x68;

std::atomic<uint16_t> distance_mm{rc::kNoSensor};
std::atomic<uint32_t> hall_pulses{0};
uint16_t speed_mm_s = 0;
int16_t temperature_x100 = 0;
uint16_t humidity_x100 = 0;

void IRAM_ATTR onHallPulse() {
  static uint32_t last_us = 0;
  const uint32_t now = micros();
  if (now - last_us > kHallDebounceUs) {
    last_us = now;
    hall_pulses.fetch_add(1, std::memory_order_relaxed);
  }
}

bool present(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

// --- MPU6500 -----------------------------------------------------------------
bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imu_address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool imuBegin() {
  if (present(0x68)) {
    imu_address = 0x68;
  } else if (present(0x69)) {
    imu_address = 0x69;
  } else {
    return false;
  }
  delay(100);
  if (!imuWrite(0x6B, 0x00)) return false;  // wake up
  delay(100);
  return imuWrite(0x1B, 0x08) &&  // gyroscope +-500 degrees per second
         imuWrite(0x1C, 0x10) &&  // accelerometer +-8 g
         imuWrite(0x1A, 0x03);    // 41 Hz low-pass filter
}

bool imuRead(int16_t accel_mg[3], int16_t gyro_ddps[3]) {
  uint8_t data[14];
  Wire.beginTransmission(imu_address);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imu_address, static_cast<uint8_t>(sizeof(data))) != sizeof(data)) return false;
  for (uint8_t &byte : data) byte = Wire.read();

  for (int axis = 0; axis < 3; axis++) {
    accel_mg[axis] = rc::accelToMilliG(rc::bigEndian16(data[2 * axis], data[2 * axis + 1]));
    gyro_ddps[axis] = rc::gyroToDeciDps(rc::bigEndian16(data[8 + 2 * axis], data[9 + 2 * axis]));
  }
  return true;
}

// --- TH06 --------------------------------------------------------------------
// A conversion takes up to 50 ms. It is started in one call and collected in a
// later one, so the distance sensor never waits for the thermometer.
void climatePoll(uint32_t now_ms) {
  enum class Phase { kIdle, kTemperature, kHumidity };
  static Phase phase = Phase::kIdle;
  static uint32_t phase_start = 0;
  static uint32_t cycle_start = 0;
  static uint16_t raw_temperature = 0;
  if (!climate_ok) return;

  auto start = [&](uint8_t command, Phase next) {
    Wire.beginTransmission(kAddressClimate);
    Wire.write(command);
    const bool sent = Wire.endTransmission() == 0;
    if (!sent) climate_valid = false;
    phase = sent ? next : Phase::kIdle;
    phase_start = now_ms;
  };
  auto collect = [](uint16_t &raw) {
    if (Wire.requestFrom(kAddressClimate, static_cast<uint8_t>(2)) != 2) return false;
    const uint8_t high = Wire.read();
    const uint8_t low = Wire.read();
    raw = static_cast<uint16_t>((high << 8) | low);
    return true;
  };

  switch (phase) {
    case Phase::kIdle:
      if (cycle_start == 0 || now_ms - cycle_start >= kClimatePeriodMs) {
        cycle_start = now_ms;
        start(0xF3, Phase::kTemperature);
      }
      break;

    case Phase::kTemperature:
      if (now_ms - phase_start < 50) break;
      if (collect(raw_temperature)) {
        start(0xF5, Phase::kHumidity);
      } else {
        climate_valid = false;
        phase = Phase::kIdle;
      }
      break;

    case Phase::kHumidity: {
      if (now_ms - phase_start < 50) break;
      uint16_t raw_humidity = 0;
      climate_valid = collect(raw_humidity);
      if (climate_valid) {
        temperature_x100 = rc::th06TemperatureX100(raw_temperature);
        humidity_x100 = rc::th06HumidityX100(raw_humidity);
      }
      phase = Phase::kIdle;
      break;
    }
  }
}

void distancePoll(uint32_t now_ms) {
  static uint32_t last = 0;
  if (!distance_ok || now_ms - last < kDistancePeriodMs) return;
  last = now_ms;

  VL53L0X_RangingMeasurementData_t measure;
  distance_sensor.rangingTest(&measure, false);
  distance_mm = rc::bumperDistance(true, measure.RangeStatus != 4, measure.RangeMilliMeter);
}

void speedPoll(uint32_t now_ms) {
  static uint32_t last = 0;
  static uint32_t last_pulses = 0;
  const uint32_t elapsed = now_ms - last;
  if (elapsed < kSpeedPeriodMs) return;

  const uint32_t pulses = hall_pulses;
  speed_mm_s = rc::wheelSpeedMmPerS(pulses - last_pulses, elapsed);
  last_pulses = pulses;
  last = now_ms;
}

}  // namespace

void sensorsBegin() {
  pinMode(kPinHall, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(kPinHall), onHallPulse, FALLING);

  Wire.begin(kPinI2cData, kPinI2cClock);
  Wire.setClock(100000);
  delay(500);

  climate_ok = present(kAddressClimate);
  distance_ok = present(kAddressDistance) && distance_sensor.begin(kAddressDistance, false, &Wire);
  imu_ok = imuBegin();
}

void sensorsPoll(uint32_t now_ms) {
  distancePoll(now_ms);
  climatePoll(now_ms);
  speedPoll(now_ms);
}

uint16_t sensorsDistance() { return distance_mm; }

void sensorsFill(rc::TelemetryPacket &packet) {
  packet.distance_mm = distance_mm;
  packet.speed_mm_s = speed_mm_s;
  packet.hall_pulses = hall_pulses;

  int16_t accel[3] = {0, 0, 0};
  int16_t gyro[3] = {0, 0, 0};
  if (imu_ok && imuRead(accel, gyro)) packet.flags |= rc::kFlagImuOk;
  memcpy(packet.accel_mg, accel, sizeof(accel));
  memcpy(packet.gyro_ddps, gyro, sizeof(gyro));

  if (climate_valid) {
    packet.flags |= rc::kFlagClimateOk;
    packet.temp_c_x100 = temperature_x100;
    packet.humidity_x100 = humidity_x100;
  }
}
