#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <Wire.h>
#include "FS.h"
#include "SD_MMC.h"
#include "driver/i2s.h"

#include "esp_camera.h"
#include <WebServer.h>
#include <Adafruit_VL53L0X.h>

// =====================================================
// CAMERA AP + SERVER
// =====================================================
// Parolă utilizată pentru rețeaua locală demonstrativă a prototipului
const char* camSSID = "RC_CAR_CAM";
const char* camPASS = "12345678";

WebServer server(80);

// =====================================================
// CAMERA ESP32-S3-CAM PINS
// =====================================================
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1

#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM     4
#define SIOC_GPIO_NUM     5

#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM       8
#define Y3_GPIO_NUM       9
#define Y2_GPIO_NUM       11

#define VSYNC_GPIO_NUM    6
#define HREF_GPIO_NUM     7
#define PCLK_GPIO_NUM     13

// =====================================================
// DISTANTA / OBSTACOL
// =====================================================
#define DIST_OFFSET_MM -40
#define STOP_DISTANCE_MM 50

uint16_t currentDistanceMM = 65535;
bool obstacleBlocked = false;
unsigned long lastDistanceRead = 0;

// =====================================================
// TB6612FNG
// =====================================================
#define PWMA 1
#define PWMB 2

#define MOTOR_PWM_FREQ 20000
#define MOTOR_PWM_RESOLUTION 8

#define CH_PWMA 2
#define CH_PWMB 3

#define MAX_PWM 130
#define SIGNAL_TIMEOUT_MS 500
#define MOVING_THRESHOLD 25

// =====================================================
// 74HC595
// DATA mutat pe GPIO42 pentru SD
// =====================================================
#define SR_DATA   42
#define SR_CLOCK  45
#define SR_LATCH  48

#define SR_AIN1       0
#define SR_AIN2       1
#define SR_BIN1       2
#define SR_BIN2       3
#define SR_HEADLIGHTS 4
#define SR_TAILLIGHTS 5
#define SR_RGB_R      6
#define SR_RGB_G      7

uint8_t shiftState = 0;

// =====================================================
// RGB LED
// =====================================================
// RED   -> 74HC595 Q6
// GREEN -> 74HC595 Q7
// BLUE  -> GPIO41
#define RGB_BLUE_PIN 41

// true = LED pornit cu HIGH.
// Pentru common cathode sau PN2222 low-side ramane true.
// Pentru common anode direct, schimbi in false.
#define RGB_ACTIVE_HIGH true

// =====================================================
// ROTIRE 360
// =====================================================
#define ROTATE_POWER 180
#define ROTATE_DURATION_MS 900

bool rotateActive = false;
unsigned long rotateStartTime = 0;
uint8_t lastRotateButton = 0;

// =====================================================
// AUDIO MAX98357A
// =====================================================
#define I2S_BCLK  14
#define I2S_LRC   21
#define I2S_DOUT  47
#define I2S_PORT I2S_NUM_0

TaskHandle_t audioTaskHandle = NULL;

enum AudioMode {
  AUDIO_NONE = 0,
  AUDIO_ENGINE = 1,
  AUDIO_REVERSE = 2,
  AUDIO_HORN = 3,
  AUDIO_STOP = 4
};

volatile uint8_t desiredAudioMode = AUDIO_NONE;
volatile uint8_t currentAudioState = AUDIO_NONE;
volatile bool sdOK = false;

// =====================================================
// I2C SENZORI
// =====================================================
#define I2C_SDA 3
#define I2C_SCL 43

Adafruit_VL53L0X lox = Adafruit_VL53L0X();
bool vl53OK = false;

#define TH06_ADDR 0x40
bool th06OK = false;

uint8_t MPU_ADDR = 0x68;
bool mpuOK = false;

// =====================================================
// HALL SENSOR
// =====================================================
#define HALL_PIN 44

volatile unsigned long hallPulses = 0;
volatile unsigned long lastHallMicros = 0;

#define WHEEL_DIAMETER_M 0.065
#define MAGNETS_PER_REV 1

float speed_ms = 0.0;
unsigned long lastSpeedCalcTime = 0;
unsigned long lastHallCountForSpeed = 0;

// =====================================================
// ESP-NOW STRUCTURI
// TREBUIE IDENTIC CU TELECOMANDA
// =====================================================
typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steering;

  uint8_t rotateButton;
  uint8_t hornButton;
  uint8_t rgbMode;
} ControlData;

typedef struct {
  uint16_t distance_mm;

  int16_t gyroX;
  int16_t gyroY;
  int16_t gyroZ;

  int16_t accX;
  int16_t accY;
  int16_t accZ;

  float speed_ms;
  unsigned long hallPulses;

  uint8_t audioState;

  int16_t tempC_x100;
  uint16_t hum_x100;
} TelemetryData;

ControlData controlData;
TelemetryData telemetry;

unsigned long lastReceiveTime = 0;
unsigned long lastTelemetrySend = 0;

uint8_t remoteMac[6];
bool remoteKnown = false;

// =====================================================
// WAV STRUCT
// =====================================================
struct WavInfo {
  uint16_t audioFormat;
  uint16_t numChannels;
  uint32_t sampleRate;
  uint32_t byteRate;
  uint16_t blockAlign;
  uint16_t bitsPerSample;
  uint32_t dataStart;
  uint32_t dataSize;
};

// =====================================================
// HALL INTERRUPT
// =====================================================
void IRAM_ATTR hallISR() {
  unsigned long now = micros();

  if (now - lastHallMicros > 5000) {
    hallPulses++;
    lastHallMicros = now;
  }
}

// =====================================================
// 74HC595
// =====================================================
void updateShiftRegister() {
  digitalWrite(SR_LATCH, LOW);
  shiftOut(SR_DATA, SR_CLOCK, MSBFIRST, shiftState);
  digitalWrite(SR_LATCH, HIGH);
}

void setShiftBit(uint8_t bit, bool state) {
  if (state) {
    shiftState |= (1 << bit);
  } else {
    shiftState &= ~(1 << bit);
  }
}

void applyShift() {
  updateShiftRegister();
}

// =====================================================
// RGB
// =====================================================
void writeRgbChannelShift(uint8_t bit, bool on) {
  bool level = RGB_ACTIVE_HIGH ? on : !on;
  setShiftBit(bit, level);
}

void writeRgbChannelGpio(uint8_t pin, bool on) {
  bool level = RGB_ACTIVE_HIGH ? on : !on;
  digitalWrite(pin, level ? HIGH : LOW);
}

void setRgbColor(bool r, bool g, bool b) {
  writeRgbChannelShift(SR_RGB_R, r);
  writeRgbChannelShift(SR_RGB_G, g);
  writeRgbChannelGpio(RGB_BLUE_PIN, b);
  applyShift();
}

void setRgbMode(uint8_t mode) {
  switch (mode) {
    case 0: setRgbColor(false, false, false); break; // off
    case 1: setRgbColor(true,  false, false); break; // red
    case 2: setRgbColor(false, true,  false); break; // green
    case 3: setRgbColor(false, false, true);  break; // blue
    case 4: setRgbColor(true,  true,  false); break; // yellow
    case 5: setRgbColor(false, true,  true);  break; // cyan
    case 6: setRgbColor(true,  false, true);  break; // magenta
    case 7: setRgbColor(true,  true,  true);  break; // white
    default: setRgbColor(false, false, false); break;
  }
}

// =====================================================
// LUMINI
// =====================================================
void setLights(bool moving) {
  if (moving) {
    setShiftBit(SR_HEADLIGHTS, true);
    setShiftBit(SR_TAILLIGHTS, false);
  } else {
    setShiftBit(SR_HEADLIGHTS, false);
    setShiftBit(SR_TAILLIGHTS, true);
  }

  applyShift();
}

// =====================================================
// MOTOARE
// =====================================================
void motorsOff() {
  setShiftBit(SR_AIN1, false);
  setShiftBit(SR_AIN2, false);
  setShiftBit(SR_BIN1, false);
  setShiftBit(SR_BIN2, false);
  applyShift();

  ledcWrite(PWMA, 0);
  ledcWrite(PWMB, 0);

  setLights(false);
}

void setLeftMotor(int speed) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);

  if (speed > 0) {
    setShiftBit(SR_AIN1, true);
    setShiftBit(SR_AIN2, false);
    ledcWrite(PWMA, speed);
  } else if (speed < 0) {
    setShiftBit(SR_AIN1, false);
    setShiftBit(SR_AIN2, true);
    ledcWrite(PWMA, -speed);
  } else {
    setShiftBit(SR_AIN1, false);
    setShiftBit(SR_AIN2, false);
    ledcWrite(PWMA, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);

  if (speed > 0) {
    setShiftBit(SR_BIN1, true);
    setShiftBit(SR_BIN2, false);
    ledcWrite(PWMB, speed);
  } else if (speed < 0) {
    setShiftBit(SR_BIN1, false);
    setShiftBit(SR_BIN2, true);
    ledcWrite(PWMB, -speed);
  } else {
    setShiftBit(SR_BIN1, false);
    setShiftBit(SR_BIN2, false);
    ledcWrite(PWMB, 0);
  }
}

void driveCar(int throttle, int steering) {
  int leftRaw = throttle + steering;
  int rightRaw = throttle - steering;

  leftRaw = constrain(leftRaw, -255, 255);
  rightRaw = constrain(rightRaw, -255, 255);

  int leftSpeed = map(leftRaw, -255, 255, -MAX_PWM, MAX_PWM);
  int rightSpeed = map(rightRaw, -255, 255, -MAX_PWM, MAX_PWM);

  setLeftMotor(leftSpeed);
  setRightMotor(rightSpeed);

  applyShift();

  bool moving = abs(leftRaw) > MOVING_THRESHOLD || abs(rightRaw) > MOVING_THRESHOLD;
  setLights(moving);
}

// =====================================================
// CAMERA
// =====================================================
bool setupCamera() {
  camera_config_t config;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    config.frame_size = FRAMESIZE_QVGA;
    config.jpeg_quality = 18;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.frame_size = FRAMESIZE_QQVGA;
    config.jpeg_quality = 20;
    config.fb_count = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();

  s->set_vflip(s, 0);
  s->set_hmirror(s, 0);

  return true;
}

void handleJpg() {
  camera_fb_t *fb = esp_camera_fb_get();

  if (!fb) {
    server.send(500, "text/plain", "Camera failed");
    return;
  }

  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send_P(200, "image/jpeg", (const char *)fb->buf, fb->len);

  esp_camera_fb_return(fb);
}

void handleRoot() {
  server.send(200, "text/plain", "RC_CAR_CAM OK. Use /jpg");
}

// =====================================================
// AUDIO WAV DIN SD
// =====================================================
uint16_t read16(File &file) {
  uint8_t b1 = file.read();
  uint8_t b2 = file.read();
  return b1 | (b2 << 8);
}

uint32_t read32(File &file) {
  uint8_t b1 = file.read();
  uint8_t b2 = file.read();
  uint8_t b3 = file.read();
  uint8_t b4 = file.read();
  return b1 | (b2 << 8) | (b3 << 16) | (b4 << 24);
}

bool readWavHeader(File &file, WavInfo &info) {
  char riff[5] = {0};
  char wave[5] = {0};

  file.readBytes(riff, 4);
  if (strcmp(riff, "RIFF") != 0) return false;

  read32(file);

  file.readBytes(wave, 4);
  if (strcmp(wave, "WAVE") != 0) return false;

  bool fmtFound = false;
  bool dataFound = false;

  while (file.available()) {
    char chunkId[5] = {0};

    if (file.readBytes(chunkId, 4) != 4) break;

    uint32_t chunkSize = read32(file);

    if (strcmp(chunkId, "fmt ") == 0) {
      info.audioFormat = read16(file);
      info.numChannels = read16(file);
      info.sampleRate = read32(file);
      info.byteRate = read32(file);
      info.blockAlign = read16(file);
      info.bitsPerSample = read16(file);

      if (chunkSize > 16) {
        file.seek(file.position() + (chunkSize - 16));
      }

      fmtFound = true;
    } else if (strcmp(chunkId, "data") == 0) {
      info.dataStart = file.position();
      info.dataSize = chunkSize;
      dataFound = true;
      break;
    } else {
      file.seek(file.position() + chunkSize);
    }
  }

  if (!fmtFound || !dataFound) return false;
  if (info.audioFormat != 1) return false;

  return true;
}

void setupI2S(uint32_t sampleRate) {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = sampleRate,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = true,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_BCLK,
    .ws_io_num = I2S_LRC,
    .data_out_num = I2S_DOUT,
    .data_in_num = I2S_PIN_NO_CHANGE
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);
}

const char* audioPathForMode(uint8_t mode) {
  switch (mode) {
    case AUDIO_ENGINE:  return "/engine.wav";
    case AUDIO_REVERSE: return "/reverse.wav";
    case AUDIO_HORN:    return "/horn.wav";
    case AUDIO_STOP:    return "/stop.wav";
    default:            return nullptr;
  }
}

void playWavFromSD(const char *path, uint8_t mode) {
  if (!sdOK || path == nullptr) {
    return;
  }

  currentAudioState = mode;

  File file = SD_MMC.open(path, "r");

  if (!file) {
    currentAudioState = AUDIO_NONE;
    return;
  }

  WavInfo wav;

  if (!readWavHeader(file, wav)) {
    file.close();
    currentAudioState = AUDIO_NONE;
    return;
  }

  if (wav.bitsPerSample != 16) {
    file.close();
    currentAudioState = AUDIO_NONE;
    return;
  }

  i2s_set_sample_rates(I2S_PORT, wav.sampleRate);
  file.seek(wav.dataStart);

  const int inputBufferSize = 2048;
  static uint8_t inputBuffer[inputBufferSize];
  static int16_t outputBuffer[inputBufferSize * 2];

  uint32_t bytesRemaining = wav.dataSize;

  while (bytesRemaining > 0) {
    if (mode != AUDIO_HORN && mode != AUDIO_STOP && desiredAudioMode != mode) {
      break;
    }

    uint32_t bytesToRead = bytesRemaining < inputBufferSize ? bytesRemaining : inputBufferSize;
    int bytesRead = file.read(inputBuffer, bytesToRead);

    if (bytesRead <= 0) break;

    int outSamples = 0;

    for (int i = 0; i < bytesRead - 1; i += 2) {
      int16_t sample = inputBuffer[i] | (inputBuffer[i + 1] << 8);

      // Daca e prea incet, schimba /2 in sample = sample;
      sample = sample / 2;

      outputBuffer[outSamples++] = sample;
      outputBuffer[outSamples++] = sample;
    }

    size_t bytesWritten = 0;

    i2s_write(
      I2S_PORT,
      outputBuffer,
      outSamples * sizeof(int16_t),
      &bytesWritten,
      portMAX_DELAY
    );

    bytesRemaining -= bytesRead;
  }

  file.close();

  if (desiredAudioMode == mode) {
    if (mode == AUDIO_HORN || mode == AUDIO_STOP) {
      desiredAudioMode = AUDIO_NONE;
    }
  }

  currentAudioState = AUDIO_NONE;
}

void audioTask(void *parameter) {
  while (true) {
    uint8_t mode = desiredAudioMode;

    if (mode == AUDIO_NONE) {
      currentAudioState = AUDIO_NONE;
      vTaskDelay(20 / portTICK_PERIOD_MS);
      continue;
    }

    const char *path = audioPathForMode(mode);

    if (path != nullptr) {
      playWavFromSD(path, mode);
    }

    vTaskDelay(5 / portTICK_PERIOD_MS);
  }
}

// =====================================================
// I2C HELPERS
// =====================================================
bool i2cDevicePresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// =====================================================
// TH06
// =====================================================
uint16_t readTH06Raw(uint8_t command) {
  Wire.beginTransmission(TH06_ADDR);
  Wire.write(command);
  Wire.endTransmission();

  delay(50);

  Wire.requestFrom(TH06_ADDR, (uint8_t)2);

  if (Wire.available() < 2) {
    return 0xFFFF;
  }

  uint16_t msb = Wire.read();
  uint16_t lsb = Wire.read();

  return (msb << 8) | lsb;
}

bool readTH06(float &temperatureC, float &humidity) {
  uint16_t rawTemp = readTH06Raw(0xF3);
  uint16_t rawHum  = readTH06Raw(0xF5);

  if (rawTemp == 0xFFFF || rawHum == 0xFFFF) {
    return false;
  }

  rawTemp &= 0xFFFC;
  rawHum  &= 0xFFFC;

  temperatureC = -46.85 + 175.72 * ((float)rawTemp / 65536.0);
  humidity = -6.0 + 125.0 * ((float)rawHum / 65536.0);

  if (humidity < 0) humidity = 0;
  if (humidity > 100) humidity = 100;

  return true;
}

// =====================================================
// MPU6500 RAW
// =====================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadBytes(uint8_t reg, uint8_t *buffer, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  Wire.requestFrom(MPU_ADDR, len);

  if (Wire.available() < len) {
    return false;
  }

  for (int i = 0; i < len; i++) {
    buffer[i] = Wire.read();
  }

  return true;
}

bool initMPU6500() {
  if (i2cDevicePresent(0x68)) {
    MPU_ADDR = 0x68;
  } else if (i2cDevicePresent(0x69)) {
    MPU_ADDR = 0x69;
  } else {
    return false;
  }

  delay(100);

  mpuWrite(0x6B, 0x00);
  delay(100);

  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1C, 0x10);
  mpuWrite(0x1A, 0x03);

  return true;
}

bool readMPU6500Raw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  uint8_t data[14];

  if (!mpuReadBytes(0x3B, data, 14)) {
    return false;
  }

  ax = (int16_t)((data[0] << 8) | data[1]);
  ay = (int16_t)((data[2] << 8) | data[3]);
  az = (int16_t)((data[4] << 8) | data[5]);

  gx = (int16_t)((data[8] << 8) | data[9]);
  gy = (int16_t)((data[10] << 8) | data[11]);
  gz = (int16_t)((data[12] << 8) | data[13]);

  return true;
}

// =====================================================
// DISTANTA CITITA PERMANENT
// =====================================================
void updateDistanceSensor() {
  if (!vl53OK) {
    currentDistanceMM = 65535;
    telemetry.distance_mm = 65535;
    return;
  }

  if (millis() - lastDistanceRead < 50) {
    return;
  }

  lastDistanceRead = millis();

  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  if (measure.RangeStatus != 4) {
    int corrected = (int)measure.RangeMilliMeter + DIST_OFFSET_MM;

    if (corrected < 0) corrected = 0;

    currentDistanceMM = corrected;
    telemetry.distance_mm = corrected;
  } else {
    currentDistanceMM = 65534;
    telemetry.distance_mm = 65534;
  }
}

// =====================================================
// VITEZA DIN HALL
// =====================================================
void updateSpeed() {
  unsigned long now = millis();

  if (now - lastSpeedCalcTime >= 500) {
    unsigned long pulsesNow = hallPulses;
    unsigned long deltaPulses = pulsesNow - lastHallCountForSpeed;

    float dt = (now - lastSpeedCalcTime) / 1000.0;
    float circumference = PI * WHEEL_DIAMETER_M;

    float revolutions = (float)deltaPulses / MAGNETS_PER_REV;
    float distance = revolutions * circumference;

    speed_ms = distance / dt;

    lastHallCountForSpeed = pulsesNow;
    lastSpeedCalcTime = now;
  }
}

// =====================================================
// TELEMETRIE
// =====================================================
void readSensorsForTelemetry() {
  telemetry.distance_mm = currentDistanceMM;

  if (mpuOK) {
    int16_t axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw;

    if (readMPU6500Raw(axRaw, ayRaw, azRaw, gxRaw, gyRaw, gzRaw)) {
      float ax_g = axRaw / 4096.0;
      float ay_g = ayRaw / 4096.0;
      float az_g = azRaw / 4096.0;

      float gx_dps = gxRaw / 65.5;
      float gy_dps = gyRaw / 65.5;
      float gz_dps = gzRaw / 65.5;

      telemetry.accX = (int16_t)(ax_g * 1000);
      telemetry.accY = (int16_t)(ay_g * 1000);
      telemetry.accZ = (int16_t)(az_g * 1000);

      telemetry.gyroX = (int16_t)(gx_dps * 10);
      telemetry.gyroY = (int16_t)(gy_dps * 10);
      telemetry.gyroZ = (int16_t)(gz_dps * 10);
    }
  } else {
    telemetry.accX = 0;
    telemetry.accY = 0;
    telemetry.accZ = 0;
    telemetry.gyroX = 0;
    telemetry.gyroY = 0;
    telemetry.gyroZ = 0;
  }

  if (th06OK) {
    float tempC = 0;
    float hum = 0;

    if (readTH06(tempC, hum)) {
      telemetry.tempC_x100 = (int16_t)(tempC * 100);
      telemetry.hum_x100 = (uint16_t)(hum * 100);
    } else {
      telemetry.tempC_x100 = 0;
      telemetry.hum_x100 = 0;
    }
  } else {
    telemetry.tempC_x100 = 0;
    telemetry.hum_x100 = 0;
  }

  telemetry.speed_ms = speed_ms;
  telemetry.hallPulses = hallPulses;
  telemetry.audioState = currentAudioState;
}

// =====================================================
// ESP-NOW
// =====================================================
void addRemotePeerIfNeeded(const uint8_t *mac) {
  if (remoteKnown && memcmp(remoteMac, mac, 6) == 0) {
    return;
  }

  memcpy(remoteMac, mac, 6);
  remoteKnown = true;

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, remoteMac, 6);
  peerInfo.channel = 1;
  peerInfo.encrypt = false;

  esp_now_add_peer(&peerInfo);
}

void updateAutoAudio(bool wantsForward, bool wantsReverse, bool obstacleClose, bool hornPressed) {
  if (hornPressed) {
    desiredAudioMode = AUDIO_HORN;
    return;
  }

  if (obstacleClose && wantsForward) {
    desiredAudioMode = AUDIO_STOP;
    return;
  }

  if (wantsForward) {
    desiredAudioMode = AUDIO_ENGINE;
    return;
  }

  if (wantsReverse) {
    desiredAudioMode = AUDIO_REVERSE;
    return;
  }

  desiredAudioMode = AUDIO_NONE;
}

void onDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len != sizeof(ControlData)) {
    return;
  }

  addRemotePeerIfNeeded(recv_info->src_addr);

  memcpy(&controlData, incomingData, sizeof(controlData));

  lastReceiveTime = millis();

  setRgbMode(controlData.rgbMode);

  // Mapping confirmat ca merge corect la deplasare
  int realThrottle = controlData.steering;
  int realSteering = -controlData.throttle;

  bool obstacleClose =
    currentDistanceMM > 0 &&
    currentDistanceMM != 65534 &&
    currentDistanceMM != 65535 &&
    currentDistanceMM < STOP_DISTANCE_MM;

  // La configurația ta:
  // realSteering < 0 = mers înainte
  // realSteering > 0 = mers înapoi
  bool wantsForward = realSteering < -MOVING_THRESHOLD;
  bool wantsReverse = realSteering > MOVING_THRESHOLD;

  obstacleBlocked = false;

  // Blocăm DOAR mersul înainte sub 5 cm.
  if (obstacleClose && wantsForward) {
    realSteering = 0;
    obstacleBlocked = true;
  }

  // Rotire 360 pornită pe front rising edge
  if (controlData.rotateButton == 1 && lastRotateButton == 0) {
    rotateActive = true;
    rotateStartTime = millis();
  }

  lastRotateButton = controlData.rotateButton;

  if (rotateActive) {
    if (millis() - rotateStartTime < ROTATE_DURATION_MS) {
      // La tine axa de stanga/dreapta este realThrottle.
      // Deci rotirea o facem pe realThrottle.
      realThrottle = ROTATE_POWER;
      realSteering = 0;
    } else {
      rotateActive = false;
    }
  }

  bool hornPressed = controlData.hornButton == 1;

  updateAutoAudio(wantsForward, wantsReverse, obstacleClose, hornPressed);

  driveCar(realThrottle, realSteering);
}

void sendTelemetry() {
  if (!remoteKnown) {
    return;
  }

  readSensorsForTelemetry();

  esp_now_send(remoteMac, (uint8_t *)&telemetry, sizeof(telemetry));
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(SR_DATA, OUTPUT);
  pinMode(SR_CLOCK, OUTPUT);
  pinMode(SR_LATCH, OUTPUT);
  pinMode(RGB_BLUE_PIN, OUTPUT);

  shiftState = 0;
  applyShift();
  setRgbMode(0);

  ledcAttachChannel(PWMA, MOTOR_PWM_FREQ, MOTOR_PWM_RESOLUTION, CH_PWMA);
  ledcAttachChannel(PWMB, MOTOR_PWM_FREQ, MOTOR_PWM_RESOLUTION, CH_PWMB);

  ledcWrite(PWMA, 0);
  ledcWrite(PWMB, 0);

  motorsOff();

  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), hallISR, FALLING);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(500);

  th06OK = i2cDevicePresent(TH06_ADDR);

  if (i2cDevicePresent(0x29)) {
    vl53OK = lox.begin(0x29, false, &Wire);
  } else {
    vl53OK = false;
  }

  mpuOK = initMPU6500();

  // SD integrat ESP32-S3-CAM
  // CLK = GPIO39, CMD = GPIO38, D0 = GPIO40
  SD_MMC.setPins(39, 38, 40);

  if (SD_MMC.begin("/sdcard", true)) {
    sdOK = true;
  } else {
    sdOK = false;
  }

  setupI2S(16000);

  xTaskCreatePinnedToCore(
    audioTask,
    "AudioTask",
    16384,
    NULL,
    1,
    &audioTaskHandle,
    0
  );

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(camSSID, camPASS, 1);

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onDataRecv);
  }

  bool camOK = setupCamera();

  if (camOK) {
    server.on("/", handleRoot);
    server.on("/jpg", HTTP_GET, handleJpg);
    server.begin();
  }

  lastReceiveTime = millis();
  lastSpeedCalcTime = millis();

  memset(&telemetry, 0, sizeof(telemetry));
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  server.handleClient();

  updateDistanceSensor();
  updateSpeed();

  if (millis() - lastReceiveTime > SIGNAL_TIMEOUT_MS) {
    motorsOff();
    desiredAudioMode = AUDIO_NONE;
    rotateActive = false;
  }

  if (millis() - lastTelemetrySend > 200) {
    lastTelemetrySend = millis();
    sendTelemetry();
  }

  delay(5);
}