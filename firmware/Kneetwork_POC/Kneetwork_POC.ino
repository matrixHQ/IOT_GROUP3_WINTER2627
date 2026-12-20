#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <driver/i2s_std.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <math.h>
#include <atomic>

// Loads local git-ignored WIFI_SSID, WIFI_PASS, and DB_URL
#include "secrets.h"

// --------------------------------
// Hardware Pins & Constants
// --------------------------------
#define STRETCH_PIN 34
#define SDA_PIN 21
#define SCL_PIN 22

#define VIBRATION_PIN 33
#define LED_PIN 32

#define I2S_BCLK 26
#define I2S_LRC 27
#define I2S_DIN 25

#define SAMPLE_RATE 32000
#define BUFFER_SIZE 256
#define AMPLITUDE 8000

// Default warning thresholds & hysteresis bands
#define DEFAULT_ANGLE_THRESHOLD   45.0f
#define ANGLE_HYSTERESIS          5.0f

// STRETCH FIX (Dec 20): lower threshold, release close to it
#define DEFAULT_STRETCH_THRESHOLD 80.0f    // v2: was 100 (v1), 250 (original)
#define STRETCH_HYSTERESIS        20.0f    // was 100; warning clears 20 below threshold

// STRETCH FIX: warn only if the stretch lasts and the knee is really bent
#define STRETCH_MIN_ANGLE  15.0f   // IMU angle must be at least this (degrees)
#define STRETCH_REQUIRE_ANGLE true // v2: set to false for bench tests (cord stretched by hand, IMU flat)
#define STRETCH_HOLD_MS    300     // condition must hold this long (ms)

// STRETCH FIX: auto re-zero when the knee is straight and still
#define REZERO_MAX_ANGLE   10.0f   // "straight" = angle below this
#define REZERO_MAX_MOVE    0.5f    // "still" = angle changed less than this since last sample
#define REZERO_RATE        0.01f   // move baseline 1% toward current value per sample

// STRETCH FIX: smoothing = average of the last N readings
#define SMOOTH_N           4       // v2: was 8, so short stretches are not averaged away

// Distinct Audio Modes (US #3 & US #13)
#define AUDIO_OFF         0
#define AUDIO_READY_CHIME 1
#define AUDIO_WARN_ALARM  2
#define AUDIO_REMOTE_TEST 3

Adafruit_BNO055 bno29(55, 0x29);
Adafruit_BNO055 bno28(55, 0x28);
Adafruit_BNO055* bno = nullptr;

i2s_chan_handle_t tx_chan = NULL;

imu::Quaternion initialOrientation;

float baselineStretch = 0;
float filteredStretch = 0;

// STRETCH FIX state
int   smoothBuf[SMOOTH_N];
int   smoothIdx = 0;
long  smoothSum = 0;
unsigned long stretchOverSince = 0;   // when the warn condition started (0 = not active)
float previousAngle = 0;

bool angleWarning = false;
bool stretchWarning = false;
bool previousWarning = false;
bool systemReady = false;

std::atomic<int> audioMode(AUDIO_OFF);
std::atomic<unsigned long> audioErrors(0);

int16_t audioBuffer[BUFFER_SIZE * 2];

unsigned long previousSample = 0;
unsigned long sampleCount = 0;
unsigned long maxProcessingUs = 0;
unsigned long maxIntervalMs = 0;

// --------------------------------
// Shared Cloud Sync State (Mutex-Protected)
// --------------------------------
SemaphoreHandle_t dataMutex;

// Telemetry (Core 1 -> Core 0)
bool   sharedReady        = false;
float  sharedAngle        = 0.0f;
int    sharedStretch      = 0;
float  sharedStretchDiff  = 0.0f;
bool   sharedWarning      = false;
String sharedReason       = "NONE";

// Rising-edge violation snapshot for /logs (Core 1 -> Core 0)
bool   pendingLogEvent = false;
float  logAngle        = 0.0f;
int    logStretch      = 0;
String logReason       = "NONE";

// Remote configuration from Dashboard (Core 0 -> Core 1)
float cfgAngleThreshold   = DEFAULT_ANGLE_THRESHOLD;
float cfgStretchThreshold = DEFAULT_STRETCH_THRESHOLD;
bool  cfgManualAlert      = false;

// --------------------------------
// Lightweight JSON Parsers
// --------------------------------
float extractJsonFloat(const String& json, const char* key, float fallback) {
  String pattern = "\"" + String(key) + "\":";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  int start = idx + pattern.length();
  while (start < (int)json.length() && json[start] == ' ') start++;
  if (start >= (int)json.length()) return fallback;
  char c = json[start];
  if (!isdigit(c) && c != '-' && c != '.') return fallback;
  return json.substring(start).toFloat();
}

bool extractJsonBool(const String& json, const char* key, bool fallback) {
  String pattern = "\"" + String(key) + "\":";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  int start = idx + pattern.length();
  while (start < (int)json.length() && json[start] == ' ') start++;
  if (json.startsWith("true", start)) return true;
  if (json.startsWith("false", start)) return false;
  return fallback;
}

// --------------------------------
// Error Checking
// --------------------------------
void checkError(esp_err_t result) {
  if (result != ESP_OK) {
    Serial.print("[FAIL] ");
    Serial.println(esp_err_to_name(result));

    digitalWrite(VIBRATION_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    audioMode.store(AUDIO_OFF);

    while (true) delay(1000);
  }
}

// --------------------------------
// Stretch Sensor (9-Sample Median Filter)
// --------------------------------
int readStretch() {
  int values[9];

  for (int i = 0; i < 9; i++) {
    values[i] = analogRead(STRETCH_PIN);
    delayMicroseconds(500);
  }

  for (int i = 0; i < 8; i++) {
    for (int j = i + 1; j < 9; j++) {
      if (values[j] < values[i]) {
        int temp = values[i];
        values[i] = values[j];
        values[j] = temp;
      }
    }
  }

  return values[4];
}

// --------------------------------
// Relative IMU Quaternion Angle
// --------------------------------
float calculateAngle(imu::Quaternion q) {
  double dot =
      initialOrientation.w() * q.w()
    + initialOrientation.x() * q.x()
    + initialOrientation.y() * q.y()
    + initialOrientation.z() * q.z();

  double norm1 = sqrt(
      initialOrientation.w() * initialOrientation.w()
    + initialOrientation.x() * initialOrientation.x()
    + initialOrientation.y() * initialOrientation.y()
    + initialOrientation.z() * initialOrientation.z());

  double norm2 = sqrt(
      q.w() * q.w()
    + q.x() * q.x()
    + q.y() * q.y()
    + q.z() * q.z());

  if (norm1 < 0.001 || norm2 < 0.001)
    return -1;

  dot = fabs(dot / (norm1 * norm2));

  if (dot > 1.0)
    dot = 1.0;

  return 2.0 * acos(dot) * 180.0 / PI;
}

// --------------------------------
// I2S Standard Audio Configuration (ESP-IDF 5.x)
// --------------------------------
void setupAudio() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 4;
  chan_cfg.dma_frame_num = BUFFER_SIZE;
  chan_cfg.auto_clear = true;

  checkError(i2s_new_channel(&chan_cfg, &tx_chan, NULL));

  i2s_std_config_t std_cfg = {};
  std_cfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
  std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.bclk = (gpio_num_t)I2S_BCLK;
  std_cfg.gpio_cfg.ws   = (gpio_num_t)I2S_LRC;
  std_cfg.gpio_cfg.dout = (gpio_num_t)I2S_DIN;
  std_cfg.gpio_cfg.din  = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.invert_flags.mclk_inv = false;
  std_cfg.gpio_cfg.invert_flags.bclk_inv = false;
  std_cfg.gpio_cfg.invert_flags.ws_inv   = false;

  checkError(i2s_channel_init_std_mode(tx_chan, &std_cfg));
  checkError(i2s_channel_enable(tx_chan));

  Serial.println("[PASS] Audio initialized");
}

// --------------------------------
// Independent Audio Task (Core 0, Priority 2)
// Distinct tones for Ready Chime, Warning Alarm, and Remote Test (US #13)
// --------------------------------
void audioTask(void* parameter) {
  float phase = 0;
  unsigned long modeStart = 0;
  int previousMode = AUDIO_OFF;

  while (true) {
    int mode = audioMode.load();

    if (mode != previousMode) {
      modeStart = millis();
      previousMode = mode;
    }

    unsigned long elapsed = millis() - modeStart;
    bool toneActive = false;
    float freqHz = 1000.0f;

    if (mode == AUDIO_READY_CHIME) {
      // Two short 880 Hz confirmation chirps (0-120 ms and 220-340 ms)
      freqHz = 880.0f;
      toneActive = (elapsed < 120) || (elapsed >= 220 && elapsed < 340);
    } else if (mode == AUDIO_WARN_ALARM) {
      // Urgent 1200 Hz rapid warning pulses (150 ms ON / 150 ms OFF)
      freqHz = 1200.0f;
      toneActive = (elapsed % 300) < 150;
    } else if (mode == AUDIO_REMOTE_TEST) {
      // Distinct 660 Hz steady pulse for physiotherapist remote test
      freqHz = 660.0f;
      toneActive = (elapsed % 600) < 400;
    }

    for (int i = 0; i < BUFFER_SIZE; i++) {
      int16_t sample = 0;

      if (toneActive)
        sample = AMPLITUDE * sin(phase);

      phase += 2.0f * PI * freqHz / SAMPLE_RATE;

      if (phase >= 2.0f * PI)
        phase -= 2.0f * PI;

      audioBuffer[2 * i] = sample;
      audioBuffer[2 * i + 1] = sample;
    }

    size_t bytesWritten = 0;

    esp_err_t result = i2s_channel_write(
      tx_chan,
      audioBuffer,
      sizeof(audioBuffer),
      &bytesWritten,
      100
    );

    if (result != ESP_OK || bytesWritten != sizeof(audioBuffer)) {
      audioErrors.fetch_add(1);
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

// --------------------------------
// Non-Blocking Firebase Sync Task (Core 0, Priority 1)
// --------------------------------
void firebaseSyncTask(void* parameter) {
  unsigned long lastConfigPull = 0;

  WiFiClientSecure client;
  client.setInsecure();

  while (true) {
    if (WiFi.status() == WL_CONNECTED) {
      bool   readySnap;
      float  angleSnap;
      int    stretchSnap;
      float  diffSnap;
      bool   warnSnap;
      String reasonSnap;

      bool   doLog;
      float  lAngle;
      int    lStretch;
      String lReason;

      xSemaphoreTake(dataMutex, portMAX_DELAY);
      readySnap   = sharedReady;
      angleSnap   = sharedAngle;
      stretchSnap = sharedStretch;
      diffSnap    = sharedStretchDiff;
      warnSnap    = sharedWarning;
      reasonSnap  = sharedReason;

      doLog       = pendingLogEvent;
      lAngle      = logAngle;
      lStretch    = logStretch;
      lReason     = logReason;
      pendingLogEvent = false;
      xSemaphoreGive(dataMutex);

      HTTPClient http;
      http.setTimeout(3000);

      // A. PUT live telemetry to /live.json (US #1, US #3, US #5)
      String liveUrl = String(DB_URL) + "/live.json";
      if (http.begin(client, liveUrl)) {
        http.addHeader("Content-Type", "application/json");
        String livePayload = "{\"ready\":" + String(readySnap ? "true" : "false") +
                             ",\"angle_deg\":" + String(angleSnap, 1) +
                             ",\"stretch_adc\":" + String(stretchSnap) +
                             ",\"stretch_diff\":" + String(diffSnap, 0) +
                             ",\"warning_active\":" + String(warnSnap ? "true" : "false") +
                             ",\"warning_reason\":\"" + reasonSnap + "\"" +
                             ",\"uptime_ms\":" + String(millis()) + "}";
        http.PUT(livePayload);
        http.end();
      }

      // B. POST server-timestamped violation record to /logs.json (US #6)
      if (doLog) {
        String logUrl = String(DB_URL) + "/logs.json";
        if (http.begin(client, logUrl)) {
          http.addHeader("Content-Type", "application/json");
          String logPayload = "{\"created_at\":{\".sv\":\"timestamp\"}"
                              ",\"angle_deg\":" + String(lAngle, 1) +
                              ",\"stretch_adc\":" + String(lStretch) +
                              ",\"reason\":\"" + lReason + "\"}";
          http.POST(logPayload);
          http.end();
        }
      }

      // C. GET remote angle/stretch settings from /config.json every ~1.2 s (US #2)
      if (millis() - lastConfigPull >= 1200) {
        lastConfigPull = millis();
        String cfgUrl = String(DB_URL) + "/config.json";
        if (http.begin(client, cfgUrl)) {
          int code = http.GET();
          if (code == 200) {
            String body = http.getString();
            if (body != "null" && body.length() > 2) {
              xSemaphoreTake(dataMutex, portMAX_DELAY);
              cfgAngleThreshold   = extractJsonFloat(body, "angle_threshold", cfgAngleThreshold);
              cfgStretchThreshold = extractJsonFloat(body, "stretch_threshold", cfgStretchThreshold);
              cfgManualAlert      = extractJsonBool(body, "manual_alert", cfgManualAlert);
              xSemaphoreGive(dataMutex);
            }
          }
          http.end();
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(450)); // ~2 Hz cloud sync
  }
}

// --------------------------------
// Wi-Fi Initialization
// --------------------------------
void setupWiFi() {
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    delay(300);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\n[PASS] WiFi connected, IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("\n[WARN] WiFi connection timed out — retrying in background");
  }
}

// --------------------------------
// System Initialization
// --------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("===== KNEETWORK POC START =====");

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(12);
  Wire.begin(SDA_PIN, SCL_PIN);

  if (bno29.begin()) {
    bno = &bno29;
    Serial.println("[PASS] BNO055 at 0x29");
  } else if (bno28.begin()) {
    bno = &bno28;
    Serial.println("[PASS] BNO055 at 0x28");
  } else {
    Serial.println("[FAIL] BNO055 not detected");
    while (true) delay(1000);
  }

  setupAudio();

  dataMutex = xSemaphoreCreateMutex();

  if (xTaskCreatePinnedToCore(audioTask, "AudioTask", 4096, NULL, 2, NULL, 0) != pdPASS) {
    Serial.println("[FAIL] Audio task creation");
    while (true) delay(1000);
  }

  // Connect Wi-Fi before sensor baseline calibration so RF power settles first
  setupWiFi();

  if (xTaskCreatePinnedToCore(firebaseSyncTask, "FirebaseSync", 16384, NULL, 1, NULL, 0) != pdPASS) {
    Serial.println("[FAIL] Firebase sync task creation");
    while (true) delay(1000);
  }

  Serial.println("Keep both sensors stationary. Calibrating...");
  delay(3000);

  initialOrientation = bno->getQuat();

  for (int i = 0; i < 30; i++) {
    baselineStretch += readStretch();
    delay(100);
  }

  baselineStretch /= 30.0f;
  filteredStretch = baselineStretch;

  // STRETCH FIX: fill the smoothing buffer with the baseline
  for (int i = 0; i < SMOOTH_N; i++) smoothBuf[i] = (int)baselineStretch;
  smoothSum = (long)baselineStretch * SMOOTH_N;

  Serial.print("Baseline stretch: ");
  Serial.println(baselineStretch);
  Serial.println("[PASS] Calibration completed");

  // US #3 & US #13: Signal device readiness via LED + double audio chime
  digitalWrite(LED_PIN, HIGH);
  audioMode.store(AUDIO_READY_CHIME);
  delay(500);
  digitalWrite(LED_PIN, LOW);
  audioMode.store(AUDIO_OFF);

  systemReady = true;
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  sharedReady = true;
  xSemaphoreGive(dataMutex);

  Serial.println("===== SYSTEM READY =====");
}

// --------------------------------
// Main Sensor & Warning Loop (Core 1)
// --------------------------------
void loop() {
  unsigned long startMs = millis();
  unsigned long startUs = micros();

  unsigned long interval = previousSample == 0 ? 0 : startMs - previousSample;
  previousSample = startMs;

  if (interval > maxIntervalMs)
    maxIntervalMs = interval;

  imu::Quaternion q = bno->getQuat();
  float angle = calculateAngle(q);

  int rawStretch = readStretch();

  if (angle < 0 || rawStretch == 0 || rawStretch == 4095) {
    digitalWrite(VIBRATION_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    audioMode.store(AUDIO_OFF);

    Serial.println("[FAIL] Invalid sensor reading");
    delay(100);
    return;
  }

  // STRETCH FIX: smoothing (moving average of the last SMOOTH_N readings)
  smoothSum -= smoothBuf[smoothIdx];
  smoothBuf[smoothIdx] = rawStretch;
  smoothSum += rawStretch;
  smoothIdx = (smoothIdx + 1) % SMOOTH_N;
  filteredStretch = (float)smoothSum / SMOOTH_N;

  // Pull-up 10 kOhm to 3V3 + flex sensor to GND: stretching increases ADC reading
  float stretchDifference = filteredStretch - baselineStretch;

  // Read latest remote thresholds from Firebase
  float activeAngleThresh;
  float activeStretchThresh;
  bool  manualAlert;

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  activeAngleThresh   = cfgAngleThreshold;
  activeStretchThresh = cfgStretchThreshold;
  manualAlert         = cfgManualAlert;
  xSemaphoreGive(dataMutex);

  float activeAngleRelease   = max(0.0f, activeAngleThresh - ANGLE_HYSTERESIS);
  float activeStretchRelease = max(0.0f, activeStretchThresh - STRETCH_HYSTERESIS);

  // IMU hysteresis
  if (angle >= activeAngleThresh)
    angleWarning = true;
  else if (angle <= activeAngleRelease)
    angleWarning = false;

  // STRETCH FIX: threshold + 300 ms duration + IMU angle agreement
  bool angleOk = !STRETCH_REQUIRE_ANGLE || (angle >= STRETCH_MIN_ANGLE);
  bool stretchCondition = (stretchDifference >= activeStretchThresh) && angleOk;

  if (stretchCondition) {
    if (stretchOverSince == 0) stretchOverSince = millis();
    if (millis() - stretchOverSince >= STRETCH_HOLD_MS) stretchWarning = true;
  } else {
    stretchOverSince = 0;
  }

  // STRETCH FIX: release close to the threshold, or when the knee straightens
  if (stretchDifference <= activeStretchRelease || (STRETCH_REQUIRE_ANGLE && angle < STRETCH_MIN_ANGLE - 5.0f))
    stretchWarning = false;

  // STRETCH FIX: auto re-zero when the knee is straight and still
  bool kneeStill = fabs(angle - previousAngle) < REZERO_MAX_MOVE;
  // v2: do not re-zero while the cord is clearly stretched, or it "eats" the stretch
  bool cordRelaxed = stretchDifference < activeStretchThresh * 0.5f;
  if (angle < REZERO_MAX_ANGLE && kneeStill && !stretchWarning && cordRelaxed) {
    baselineStretch += REZERO_RATE * (filteredStretch - baselineStretch);
  }
  previousAngle = angle;

  bool sensorWarning = angleWarning || stretchWarning;
  bool warning = sensorWarning || manualAlert;

  // Actuate Vibration, LED, and Distinct Audio Tone (US #1, US #5, US #13)
  digitalWrite(VIBRATION_PIN, warning ? HIGH : LOW);
  digitalWrite(LED_PIN, warning ? HIGH : LOW);

  if (sensorWarning) {
    audioMode.store(AUDIO_WARN_ALARM);
  } else if (manualAlert) {
    audioMode.store(AUDIO_REMOTE_TEST);
  } else {
    audioMode.store(AUDIO_OFF);
  }

  String reason = "NONE";
  if (angleWarning && stretchWarning) {
    reason = "ANGLE+STRETCH";
  } else if (angleWarning) {
    reason = "ANGLE";
  } else if (stretchWarning) {
    reason = "STRETCH";
  } else if (manualAlert) {
    reason = "REMOTE_TEST";
  }

  // Publish state to Core 0 cloud task
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  sharedReady       = systemReady;
  sharedAngle       = angle;
  sharedStretch     = (int)round(filteredStretch);
  sharedStretchDiff = stretchDifference;
  sharedWarning     = warning;
  sharedReason      = reason;

  // Log sensor breaches on rising edge (US #6)
  if (sensorWarning && !previousWarning) {
    pendingLogEvent = true;
    logAngle        = angle;
    logStretch      = (int)round(filteredStretch);
    logReason       = reason;
  }
  xSemaphoreGive(dataMutex);

  previousWarning = sensorWarning;

  unsigned long processingUs = micros() - startUs;
  if (processingUs > maxProcessingUs)
    maxProcessingUs = processingUs;

  sampleCount++;

  Serial.print("Sample: ");
  Serial.print(sampleCount);
  Serial.print(" | Angle: ");
  Serial.print(angle, 1);
  Serial.print("° (Thresh: ");
  Serial.print(activeAngleThresh, 0);
  Serial.print("°) | StretchDiff: ");
  Serial.print(stretchDifference, 0);
  Serial.print(" | Baseline: ");          // STRETCH FIX: show re-zero working
  Serial.print(baselineStretch, 0);
  Serial.print(" | Status: ");
  Serial.print(warning ? reason : "OK");
  Serial.print(" | Proc: ");
  Serial.print(processingUs / 1000.0, 2);
  Serial.println(" ms");

  unsigned long elapsed = millis() - startMs;
  if (elapsed < 100)
    delay(100 - elapsed);
}
