#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <driver/i2s.h>
#include <math.h>
#include <atomic>

// Sensor pins
#define STRETCH_PIN 34
#define SDA_PIN 21
#define SCL_PIN 22

// Updated warning output pins
#define VIBRATION_PIN 33
#define LED_PIN 32

// Updated audio pins
#define I2S_BCLK 26
#define I2S_LRC 27
#define I2S_DIN 25

#define SAMPLE_RATE 32000
#define BUFFER_SIZE 256
#define AMPLITUDE 8000

// Warning thresholds
#define ANGLE_THRESHOLD 45.0
#define ANGLE_RELEASE 40.0

#define STRETCH_THRESHOLD 250
#define STRETCH_RELEASE 150

Adafruit_BNO055 bno29(55, 0x29);
Adafruit_BNO055 bno28(55, 0x28);
Adafruit_BNO055* bno = nullptr;

imu::Quaternion initialOrientation;

float baselineStretch = 0;
float filteredStretch = 0;

bool angleWarning = false;
bool stretchWarning = false;

std::atomic<bool> audioEnabled(false);
std::atomic<unsigned long> audioErrors(0);

int16_t audioBuffer[BUFFER_SIZE * 2];

unsigned long previousSample = 0;
unsigned long sampleCount = 0;
unsigned long maxProcessingUs = 0;
unsigned long maxIntervalMs = 0;

// --------------------------------
// Error checking
// --------------------------------

void checkError(esp_err_t result) {
  if (result != ESP_OK) {
    Serial.print("[FAIL] ");
    Serial.println(esp_err_to_name(result));

    digitalWrite(VIBRATION_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    audioEnabled.store(false);

    while (true) delay(1000);
  }
}

// --------------------------------
// Stretch sensor
// --------------------------------

int readStretch() {
  int values[9];

  for (int i = 0; i < 9; i++) {
    values[i] = analogRead(STRETCH_PIN);
    delayMicroseconds(500);
  }

  // Median filter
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
// Relative IMU rotation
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

  if (!isfinite(norm1) || !isfinite(norm2) ||
      norm1 < 0.001 || norm2 < 0.001) {
    return -1;
  }

  dot = fabs(dot / (norm1 * norm2));

  if (dot > 1.0)
    dot = 1.0;

  return 2.0 * acos(dot) * 180.0 / PI;
}

// --------------------------------
// Audio configuration
// --------------------------------

void setupAudio() {
  i2s_config_t config = {};

  config.mode = (i2s_mode_t)(
    I2S_MODE_MASTER | I2S_MODE_TX
  );

  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  config.dma_buf_count = 4;
  config.dma_buf_len = BUFFER_SIZE;
  config.tx_desc_auto_clear = true;

  i2s_pin_config_t pins = {};

  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK;
  pins.ws_io_num = I2S_LRC;
  pins.data_out_num = I2S_DIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  checkError(i2s_driver_install(
    I2S_NUM_0, &config, 0, NULL));

  checkError(i2s_set_pin(I2S_NUM_0, &pins));

  i2s_zero_dma_buffer(I2S_NUM_0);

  Serial.println("[PASS] Audio initialized");
}

// --------------------------------
// Independent audio task
// --------------------------------

void audioTask(void* parameter) {
  float phase = 0;
  unsigned long toneStart = 0;
  bool previousEnabled = false;

  while (true) {
    bool enabled = audioEnabled.load();

    if (enabled && !previousEnabled)
      toneStart = millis();

    previousEnabled = enabled;

    // Beep for 300 ms every second
    bool beep = enabled &&
      ((millis() - toneStart) % 1000 < 300);

    for (int i = 0; i < BUFFER_SIZE; i++) {
      int16_t sample = 0;

      if (beep)
        sample = AMPLITUDE * sin(phase);

      phase += 2.0 * PI * 1000 / SAMPLE_RATE;

      if (phase >= 2.0 * PI)
        phase -= 2.0 * PI;

      audioBuffer[2 * i] = sample;
      audioBuffer[2 * i + 1] = sample;
    }

    size_t bytesWritten = 0;

    esp_err_t result = i2s_write(
      I2S_NUM_0,
      audioBuffer,
      sizeof(audioBuffer),
      &bytesWritten,
      pdMS_TO_TICKS(100)
    );

    if (result != ESP_OK ||
        bytesWritten != sizeof(audioBuffer)) {

      audioErrors.fetch_add(1);
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
}

// --------------------------------
// Initialization
// --------------------------------

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("===== IT-7 START =====");

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(12);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // Automatically detect BNO055 address
  if (bno29.begin()) {
    bno = &bno29;
    Serial.println("[PASS] BNO055 at 0x29");
  }
  else if (bno28.begin()) {
    bno = &bno28;
    Serial.println("[PASS] BNO055 at 0x28");
  }
  else {
    Serial.println("[FAIL] BNO055 not detected");

    while (true) delay(1000);
  }

  setupAudio();

  // Run audio independently on Core 0
  BaseType_t taskResult = xTaskCreatePinnedToCore(
    audioTask,
    "AudioTask",
    4096,
    NULL,
    2,
    NULL,
    0
  );

  if (taskResult != pdPASS) {
    Serial.println("[FAIL] Audio task creation");

    while (true) delay(1000);
  }

  Serial.println("Keep both sensors stationary.");
  Serial.println("Calibrating for approximately 6 seconds...");

  delay(3000);

  initialOrientation = bno->getQuat();

  // Collect stretch baseline measurements
  for (int i = 0; i < 30; i++) {
    baselineStretch += readStretch();
    delay(100);
  }

  baselineStretch /= 30.0;
  filteredStretch = baselineStretch;

  Serial.print("Baseline stretch: ");
  Serial.println(baselineStretch);

  // Updated thresholds for reversed voltage divider
  Serial.print("Stretch warning above: ");
  Serial.println(
    baselineStretch + STRETCH_THRESHOLD
  );

  Serial.print("Stretch release below: ");
  Serial.println(
    baselineStretch + STRETCH_RELEASE
  );

  Serial.println("[PASS] Calibration completed");

  // Initial audio, LED and vibration check
  Serial.println("Testing all warning outputs...");

  digitalWrite(VIBRATION_PIN, HIGH);
  digitalWrite(LED_PIN, HIGH);
  audioEnabled.store(true);

  delay(2000);

  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);
  audioEnabled.store(false);

  delay(1000);

  Serial.println("===== SYSTEM READY =====");
  Serial.println("===== TEST READY =====");
}

// --------------------------------
// Main sensor and warning loop
// --------------------------------

void loop() {
  unsigned long startMs = millis();
  unsigned long startUs = micros();

  unsigned long interval = previousSample == 0
    ? 0 : startMs - previousSample;

  previousSample = startMs;

  if (interval > maxIntervalMs)
    maxIntervalMs = interval;

  // Read IMU
  imu::Quaternion q = bno->getQuat();

  float angle = calculateAngle(q);

  // Read stretch sensor
  int rawStretch = readStretch();

  // Validate sensor readings
  if (!isfinite(angle) || angle < 0 ||
      rawStretch == 0 || rawStretch == 4095) {

    digitalWrite(VIBRATION_PIN, LOW);
    digitalWrite(LED_PIN, LOW);
    audioEnabled.store(false);

    Serial.println("[FAIL] Invalid sensor reading");

    delay(100);
    return;
  }

  // Exponential smoothing
  filteredStretch =
    0.3 * rawStretch + 0.7 * filteredStretch;

  // Updated for the reversed voltage divider
  float stretchDifference =
    filteredStretch - baselineStretch;

  // IMU hysteresis
  if (angle >= ANGLE_THRESHOLD)
    angleWarning = true;

  else if (angle <= ANGLE_RELEASE)
    angleWarning = false;

  // Stretch hysteresis
  if (stretchDifference >= STRETCH_THRESHOLD)
    stretchWarning = true;

  else if (stretchDifference <= STRETCH_RELEASE)
    stretchWarning = false;

  // Combined warning decision
  bool warning = angleWarning || stretchWarning;

  // Activate all warning outputs
  digitalWrite(VIBRATION_PIN, warning ? HIGH : LOW);
  digitalWrite(LED_PIN, warning ? HIGH : LOW);

  audioEnabled.store(warning);

  // Measure processing time
  unsigned long processingUs = micros() - startUs;

  if (processingUs > maxProcessingUs)
    maxProcessingUs = processingUs;

  sampleCount++;

  // --------------------------------
  // Print measurements
  // --------------------------------

  Serial.print("Sample: ");
  Serial.print(sampleCount);

  Serial.print(" | Angle: ");
  Serial.print(angle, 2);

  Serial.print(" | Raw stretch: ");
  Serial.print(rawStretch);

  Serial.print(" | Filtered stretch: ");
  Serial.print(filteredStretch, 2);

  Serial.print(" | Stretch diff: ");
  Serial.print(stretchDifference, 2);

  Serial.print(" | Angle warning: ");
  Serial.print(angleWarning ? "YES" : "NO");

  Serial.print(" | Stretch warning: ");
  Serial.print(stretchWarning ? "YES" : "NO");

  Serial.print(" | Vibration: ");
  Serial.print(warning ? "ON" : "OFF");

  Serial.print(" | LED: ");
  Serial.print(warning ? "ON" : "OFF");

  Serial.print(" | Audio: ");
  Serial.print(warning ? "ENABLED" : "OFF");

  Serial.print(" | Processing: ");
  Serial.print(processingUs / 1000.0, 2);
  Serial.print(" ms");

  Serial.print(" | Interval: ");
  Serial.print(interval);
  Serial.println(" ms");

  // --------------------------------
  // Periodic performance summary
  // --------------------------------

  if (sampleCount % 100 == 0) {
    Serial.println("===== PERFORMANCE SUMMARY =====");

    Serial.print("Total samples: ");
    Serial.println(sampleCount);

    Serial.print("Max processing time: ");
    Serial.print(maxProcessingUs / 1000.0, 2);
    Serial.println(" ms");

    Serial.print("Max sampling interval: ");
    Serial.print(maxIntervalMs);
    Serial.println(" ms");

    Serial.print("Audio errors: ");
    Serial.println(audioErrors.load());

    Serial.println("===============================");
  }

  // Maintain approximately 100 ms sampling interval
  unsigned long elapsed = millis() - startMs;

  if (elapsed < 100)
    delay(100 - elapsed);
}
