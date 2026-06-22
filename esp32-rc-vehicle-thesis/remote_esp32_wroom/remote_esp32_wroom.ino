#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <TFT_eSPI.h>
#include <HTTPClient.h>
#include <TJpg_Decoder.h>

// =====================================================
// DISPLAY
// =====================================================
TFT_eSPI tft = TFT_eSPI();

// =====================================================
// PINI TELECOMANDA
// =====================================================
#define THROTTLE_PIN 35
#define STEERING_PIN 34

#define ROTATE_BUTTON_PIN 32
#define HORN_BUTTON_PIN   33
#define RGB_BUTTON_PIN    13
#define TAB_BUTTON_PIN    14

// =====================================================
// SETARI
// =====================================================
#define ADC_MAX 4095
#define DEADZONE 350
#define OUTPUT_DEADZONE 25

#define SEND_INTERVAL_MS 50
#define DISPLAY_INTERVAL_MS 80
#define ESPNOW_CHANNEL 1

// =====================================================
// CAMERA WIFI
// =====================================================
// Parolă utilizată pentru rețeaua locală demonstrativă a prototipului
const char* camSSID = "RC_CAR_CAM";
const char* camPASS = "12345678";
const char* camJpgURL = "http://192.168.4.1/jpg";

#define CAMERA_REFRESH_MS 180
#define JPG_MAX_SIZE 50000

uint8_t *jpgBuffer = nullptr;
unsigned long lastCameraFrame = 0;

// broadcast către mașină
uint8_t receiverAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// =====================================================
// CONTROL DATA TELECOMANDA -> MASINA
// =====================================================
typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steering;

  uint8_t rotateButton;
  uint8_t hornButton;
  uint8_t rgbMode;
} ControlData;

ControlData controlData;

// =====================================================
// TELEMETRIE MASINA -> TELECOMANDA
// =====================================================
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

TelemetryData telemetry;

// =====================================================
// VARIABILE
// =====================================================
int centerThrottle = 2048;
int centerSteering = 2048;

unsigned long lastSendTime = 0;
unsigned long lastDisplayTime = 0;
unsigned long lastTelemetryTime = 0;

String sendStatus = "WAIT";
uint32_t packetCounter = 0;

uint8_t currentTab = 0;
uint8_t rgbMode = 0;

bool lastTabButton = HIGH;
bool lastRgbButton = HIGH;

unsigned long lastTabDebounce = 0;
unsigned long lastRgbDebounce = 0;

#define DEBOUNCE_MS 250

// =====================================================
// CITIRE ADC
// =====================================================
int readAnalogAverage(int pin) {
  long sum = 0;

  for (int i = 0; i < 10; i++) {
    sum += analogRead(pin);
    delayMicroseconds(300);
  }

  return sum / 10;
}

int mapJoystick(int value, int center) {
  int delta = value - center;

  if (abs(delta) < DEADZONE) return 0;

  int output = 0;

  if (delta > 0) {
    output = map(delta, DEADZONE, ADC_MAX - center, 0, 255);
  } else {
    output = map(delta, -DEADZONE, -center, 0, -255);
  }

  output = constrain(output, -255, 255);

  if (abs(output) < OUTPUT_DEADZONE) output = 0;

  return output;
}

// =====================================================
// ESP-NOW CALLBACKS
// =====================================================
void onDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  sendStatus = status == ESP_NOW_SEND_SUCCESS ? "OK" : "ERR";
}

void onDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
  if (len == sizeof(TelemetryData)) {
    memcpy(&telemetry, incomingData, sizeof(telemetry));
    lastTelemetryTime = millis();
  }
}

// =====================================================
// CAMERA
// =====================================================
void ensureCameraWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;

  WiFi.disconnect();
  delay(100);
  WiFi.begin(camSSID, camPASS);

  unsigned long startAttempt = millis();

  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 3000) {
    delay(100);
  }

  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
}

bool tftJpgOutput(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t *bitmap) {
  if (y >= tft.height()) return false;
  tft.pushImage(x, y, w, h, bitmap);
  return true;
}

void fetchAndDrawCameraFrame() {
  if (millis() - lastCameraFrame < CAMERA_REFRESH_MS) return;

  lastCameraFrame = millis();

  ensureCameraWiFi();

  if (WiFi.status() != WL_CONNECTED) {
    tft.setTextSize(2);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.fillRect(10, 40, 220, 30, TFT_BLACK);
    tft.setCursor(10, 45);
    tft.print("WiFi WAIT");
    return;
  }

  HTTPClient http;
  http.begin(camJpgURL);

  int code = http.GET();

  if (code == HTTP_CODE_OK) {
    int len = http.getSize();

    if (len > 0 && len < JPG_MAX_SIZE) {
      if (jpgBuffer == nullptr) {
        jpgBuffer = (uint8_t *)malloc(JPG_MAX_SIZE);
      }

      if (jpgBuffer != nullptr) {
        WiFiClient *stream = http.getStreamPtr();
        int bytesRead = stream->readBytes(jpgBuffer, len);

        if (bytesRead == len) {
          TJpgDec.drawJpg(0, 0, jpgBuffer, len);
        }
      }
    }
  } else {
    tft.setTextSize(2);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.fillRect(10, 40, 220, 30, TFT_BLACK);
    tft.setCursor(10, 45);
    tft.print("JPG ERR");
  }

  http.end();
}

// =====================================================
// BUTOANE
// =====================================================
void handleTabButton() {
  bool state = digitalRead(TAB_BUTTON_PIN);

  if (lastTabButton == HIGH && state == LOW) {
    if (millis() - lastTabDebounce > DEBOUNCE_MS) {
      lastTabDebounce = millis();

      currentTab++;
      if (currentTab > 1) currentTab = 0;

      if (currentTab == 0) drawTelemetryStatic();
      else drawCameraStatic();
    }
  }

  lastTabButton = state;
}

void handleRgbButton() {
  bool state = digitalRead(RGB_BUTTON_PIN);

  if (lastRgbButton == HIGH && state == LOW) {
    if (millis() - lastRgbDebounce > DEBOUNCE_MS) {
      lastRgbDebounce = millis();

      rgbMode++;
      if (rgbMode > 7) rgbMode = 0;
    }
  }

  lastRgbButton = state;
}

// =====================================================
// DISPLAY
// =====================================================
void drawCenteredBar(int x, int y, int w, int h, int value, const char *label) {
  value = constrain(value, -255, 255);

  int centerX = x + w / 2;

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.fillRect(x, y - 13, w, 11, TFT_BLACK);
  tft.setCursor(x, y - 12);
  tft.print(label);

  tft.drawRect(x, y, w, h, TFT_WHITE);
  tft.fillRect(x + 2, y + 2, w - 4, h - 4, TFT_BLACK);
  tft.drawLine(centerX, y + 1, centerX, y + h - 2, TFT_DARKGREY);

  int fillW = map(abs(value), 0, 255, 0, (w / 2) - 3);

  if (value > 0) {
    tft.fillRect(centerX + 2, y + 3, fillW, h - 6, TFT_GREEN);
  } else if (value < 0) {
    tft.fillRect(centerX - fillW, y + 3, fillW, h - 6, TFT_RED);
  }
}

void drawTelemetryStatic() {
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(12, 5);
  tft.println("TAB: TELEMETRIE");

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);

  tft.setCursor(10, 35);  tft.print("DIST:");
  tft.setCursor(120, 35); tft.print("TEMP:");

  tft.setCursor(10, 52);  tft.print("HUM:");
  tft.setCursor(120, 52); tft.print("AUDIO:");

  tft.setCursor(10, 70);  tft.print("VIT:");
  tft.setCursor(120, 70); tft.print("HALL:");

  drawCenteredBar(10, 105, 220, 18, 0, "SPATE / FATA");
  drawCenteredBar(10, 150, 220, 18, 0, "STANGA / DREAPTA");

  tft.setCursor(10, 185);  tft.print("GYRO X:");
  tft.setCursor(10, 202);  tft.print("GYRO Y:");
  tft.setCursor(10, 219);  tft.print("GYRO Z:");

  tft.setCursor(120, 185); tft.print("ACC X:");
  tft.setCursor(120, 202); tft.print("ACC Y:");
  tft.setCursor(120, 219); tft.print("ACC Z:");

  tft.setCursor(10, 245);  tft.print("THR:");
  tft.setCursor(120, 245); tft.print("STR:");

  tft.setCursor(10, 265);  tft.print("TX:");
  tft.setCursor(120, 265); tft.print("PKT:");

  tft.setCursor(10, 285);  tft.print("RGB:");
  tft.setCursor(75, 285);  tft.print("ROT:");
  tft.setCursor(140, 285); tft.print("HORN:");

  tft.setCursor(10, 303);  tft.print("TEL:");
}

void drawTelemetryUpdate() {
  tft.setTextSize(1);

  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.fillRect(48, 35, 65, 10, TFT_BLACK);
  tft.setCursor(48, 35);

  if (telemetry.distance_mm == 65535) tft.print("NO VL");
  else if (telemetry.distance_mm == 65534) tft.print("RANGE");
  else {
    tft.print(telemetry.distance_mm);
    tft.print("mm");
  }

  tft.fillRect(160, 35, 70, 10, TFT_BLACK);
  tft.setCursor(160, 35);
  tft.print(telemetry.tempC_x100 / 100.0, 1);
  tft.print("C");

  tft.fillRect(48, 52, 65, 10, TFT_BLACK);
  tft.setCursor(48, 52);
  tft.print(telemetry.hum_x100 / 100.0, 1);
  tft.print("%");

  tft.fillRect(165, 52, 65, 10, TFT_BLACK);
  tft.setCursor(165, 52);

  if (telemetry.audioState == 0) tft.print("none");
  else if (telemetry.audioState == 1) tft.print("engine");
  else if (telemetry.audioState == 2) tft.print("reverse");
  else if (telemetry.audioState == 3) tft.print("horn");
  else if (telemetry.audioState == 4) tft.print("stop");
  else tft.print("?");

  tft.fillRect(48, 70, 65, 10, TFT_BLACK);
  tft.setCursor(48, 70);
  tft.print(telemetry.speed_ms, 2);
  tft.print("m/s");

  tft.fillRect(160, 70, 75, 10, TFT_BLACK);
  tft.setCursor(160, 70);
  tft.print(telemetry.hallPulses);

  drawCenteredBar(10, 105, 220, 18, controlData.throttle, "SPATE / FATA");
  drawCenteredBar(10, 150, 220, 18, -controlData.steering, "STANGA / DREAPTA");

  tft.setTextColor(TFT_LIGHTGREY, TFT_BLACK);

  tft.fillRect(60, 185, 55, 10, TFT_BLACK);
  tft.setCursor(60, 185);
  tft.print(telemetry.gyroX);

  tft.fillRect(60, 202, 55, 10, TFT_BLACK);
  tft.setCursor(60, 202);
  tft.print(telemetry.gyroY);

  tft.fillRect(60, 219, 55, 10, TFT_BLACK);
  tft.setCursor(60, 219);
  tft.print(telemetry.gyroZ);

  tft.fillRect(170, 185, 55, 10, TFT_BLACK);
  tft.setCursor(170, 185);
  tft.print(telemetry.accX);

  tft.fillRect(170, 202, 55, 10, TFT_BLACK);
  tft.setCursor(170, 202);
  tft.print(telemetry.accY);

  tft.fillRect(170, 219, 55, 10, TFT_BLACK);
  tft.setCursor(170, 219);
  tft.print(telemetry.accZ);

  tft.setTextColor(TFT_WHITE, TFT_BLACK);

  tft.fillRect(45, 245, 65, 10, TFT_BLACK);
  tft.setCursor(45, 245);
  tft.print(controlData.throttle);

  tft.fillRect(155, 245, 65, 10, TFT_BLACK);
  tft.setCursor(155, 245);
  tft.print(controlData.steering);

  tft.fillRect(35, 265, 55, 10, TFT_BLACK);
  tft.setCursor(35, 265);

  if (sendStatus == "OK") tft.setTextColor(TFT_GREEN, TFT_BLACK);
  else tft.setTextColor(TFT_RED, TFT_BLACK);

  tft.print(sendStatus);

  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.fillRect(150, 265, 80, 10, TFT_BLACK);
  tft.setCursor(150, 265);
  tft.print(packetCounter);

  tft.fillRect(38, 285, 30, 10, TFT_BLACK);
  tft.setCursor(38, 285);
  tft.print(rgbMode);

  tft.fillRect(105, 285, 25, 10, TFT_BLACK);
  tft.setCursor(105, 285);
  tft.print(controlData.rotateButton ? "ON" : "OFF");

  tft.fillRect(180, 285, 35, 10, TFT_BLACK);
  tft.setCursor(180, 285);
  tft.print(controlData.hornButton ? "ON" : "OFF");

  tft.fillRect(45, 303, 140, 10, TFT_BLACK);
  tft.setCursor(45, 303);

  if (millis() - lastTelemetryTime < 1000) {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("OK");
  } else {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.print("WAIT");
  }
}

void drawCameraStatic() {
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  ensureCameraWiFi();

  tft.setTextSize(2);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setCursor(10, 10);
  tft.println("CAMERA");

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(10, 35);

  if (WiFi.status() == WL_CONNECTED) tft.print("WiFi OK");
  else tft.print("WiFi WAIT");
}

void drawCameraUpdate() {
  fetchAndDrawCameraFrame();
}

// =====================================================
// CALIBRARE
// =====================================================
void calibrateJoysticks() {
  long sumThrottle = 0;
  long sumSteering = 0;

  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);

  tft.setTextSize(2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(20, 70);
  tft.println("Calibrare");
  tft.setCursor(20, 110);
  tft.println("Nu atinge");
  tft.setCursor(20, 140);
  tft.println("joystick-urile");

  delay(2000);

  for (int i = 0; i < 200; i++) {
    sumThrottle += analogRead(THROTTLE_PIN);
    sumSteering += analogRead(STEERING_PIN);
    delay(5);
  }

  centerThrottle = sumThrottle / 200;
  centerSteering = sumSteering / 200;
}

// =====================================================
// TRIMITERE CONTROL
// =====================================================
void sendControl() {
  int rawThrottle = readAnalogAverage(THROTTLE_PIN);
  int rawSteering = readAnalogAverage(STEERING_PIN);

  int throttle = mapJoystick(rawThrottle, centerThrottle);
  int steering = mapJoystick(rawSteering, centerSteering);

  throttle = -throttle;
  steering = steering;

  if (abs(throttle) < OUTPUT_DEADZONE) throttle = 0;
  if (abs(steering) < OUTPUT_DEADZONE) steering = 0;

  controlData.throttle = throttle;
  controlData.steering = steering;

  controlData.rotateButton = digitalRead(ROTATE_BUTTON_PIN) == LOW ? 1 : 0;
  controlData.hornButton = digitalRead(HORN_BUTTON_PIN) == LOW ? 1 : 0;
  controlData.rgbMode = rgbMode;

  esp_err_t result = esp_now_send(
    receiverAddress,
    (uint8_t *)&controlData,
    sizeof(controlData)
  );

  packetCounter++;

  if (result != ESP_OK) sendStatus = "ERR";
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);

  tft.setTextColor(TFT_GREEN, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(20, 70);
  tft.println("Display OK");
  delay(800);

  pinMode(ROTATE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(HORN_BUTTON_PIN, INPUT_PULLUP);
  pinMode(RGB_BUTTON_PIN, INPUT_PULLUP);
  pinMode(TAB_BUTTON_PIN, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(THROTTLE_PIN, ADC_11db);
  analogSetPinAttenuation(STEERING_PIN, ADC_11db);

  calibrateJoysticks();

  WiFi.mode(WIFI_STA);
  WiFi.begin(camSSID, camPASS);

  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.setCursor(20, 80);
  tft.println("Conectare");
  tft.setCursor(20, 110);
  tft.println("camera WiFi");

  unsigned long wifiStart = millis();

  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 5000) {
    delay(100);
  }

  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  TJpgDec.setSwapBytes(true);
  TJpgDec.setJpgScale(1);
  TJpgDec.setCallback(tftJpgOutput);

  if (esp_now_init() != ESP_OK) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(20, 100);
    tft.println("ESP-NOW ERR");
    return;
  }

  esp_now_register_send_cb(onDataSent);
  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverAddress, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.setTextSize(2);
    tft.setCursor(20, 100);
    tft.println("PEER ERR");
    return;
  }

  memset(&telemetry, 0, sizeof(telemetry));

  currentTab = 0;
  drawTelemetryStatic();
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  handleTabButton();
  handleRgbButton();

  if (millis() - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = millis();
    sendControl();
  }

  if (currentTab == 0) {
    if (millis() - lastDisplayTime >= DISPLAY_INTERVAL_MS) {
      lastDisplayTime = millis();
      drawTelemetryUpdate();
    }
  } else {
    drawCameraUpdate();
  }
}