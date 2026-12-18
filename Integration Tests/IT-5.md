#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <driver/i2s.h>
#include <math.h>

// GPIO pins according to the new wiring guide
#define STRETCH_PIN 34
#define SDA_PIN 21
#define SCL_PIN 22

// Updated MAX98357A connections
#define I2S_BCLK 26
#define I2S_LRC  27
#define I2S_DIN  25

#define SAMPLE_RATE 32000
#define BUFFER_SIZE 256
#define AMPLITUDE 8000

Adafruit_BNO055 bno28(55, 0x28);
Adafruit_BNO055 bno29(55, 0x29);
Adafruit_BNO055* bno = nullptr;

int16_t audioBuffer[BUFFER_SIZE * 2];

unsigned long testStart;
unsigned long lastSample = 0;
int previousStage = -1;

float phase = 0;

struct Statistics {
  int count = 0;
  double sum = 0;
  double sumSquared = 0;
  int saturated = 0;

  void add(int value) {
    count++;
    sum += value;
    sumSquared += (double)value * value;

    if (value == 0 || value == 4095)
      saturated++;
  }

  double mean() {
    return count ? sum / count : 0;
  }

  double stddev() {
    if (!count) return 0;

    return sqrt(fmax(0,
      sumSquared / count - mean() * mean()));
  }
};

Statistics audioOff;
Statistics audioOn;

void checkError(esp_err_t result) {
  if (result != ESP_OK) {
    Serial.print("[FAIL] ");
    Serial.println(esp_err_to_name(result));

    while (true) delay(1000);
  }
}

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

void updateAudio(bool enabled) {
  for (int i = 0; i < BUFFER_SIZE; i++) {
    int16_t sample = 0;

    if (enabled) {
      sample = AMPLITUDE * sin(phase);
    }

    phase += 2.0 * PI * 1000 / SAMPLE_RATE;

    if (phase >= 2.0 * PI)
      phase -= 2.0 * PI;

    audioBuffer[2 * i] = sample;
    audioBuffer[2 * i + 1] = sample;
  }

  size_t bytesWritten = 0;

  checkError(i2s_write(
    I2S_NUM_0,
    audioBuffer,
    sizeof(audioBuffer),
    &bytesWritten,
    pdMS_TO_TICKS(1000)
  ));

  if (bytesWritten != sizeof(audioBuffer)) {
    Serial.println("[FAIL] Incomplete audio data");

    while (true) delay(1000);
  }
}

void printStats(const char* name, Statistics &s) {
  Serial.println(name);

  Serial.print("Samples: ");
  Serial.println(s.count);

  Serial.print("Mean stretch: ");
  Serial.println(s.mean(), 2);

  Serial.print("Standard deviation: ");
  Serial.println(s.stddev(), 2);

  Serial.print("Saturated samples: ");
  Serial.println(s.saturated);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  pinMode(STRETCH_PIN, INPUT);
  analogReadResolution(12);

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

  Serial.println("Keep both sensors stationary for 6 seconds");

  // Maintain silent audio during initialization
  unsigned long calibrationStart = millis();

  while (millis() - calibrationStart < 6000) {
    updateAudio(false);
  }

  Serial.println("===== SYSTEM READY =====");
  Serial.println("===== IT-5 START =====");

  testStart = millis();
  lastSample = testStart;
}

void loop() {
  unsigned long elapsed = millis() - testStart;

  // Finish after 40 seconds
  if (elapsed >= 40000) {
    i2s_zero_dma_buffer(I2S_NUM_0);
    i2s_stop(I2S_NUM_0);

    Serial.println("\n===== IT-5 RESULTS =====");

    printStats("AUDIO OFF", audioOff);
    printStats("AUDIO ON", audioOn);

    Serial.print("Mean difference: ");
    Serial.println(
      fabs(audioOn.mean() - audioOff.mean()), 2
    );

    Serial.println("===== TEST COMPLETED =====");

    while (true) delay(1000);
  }

  int stage = elapsed < 10000 ? 0 :
              elapsed < 20000 ? 1 : 2;

  if (stage != previousStage) {
    if (stage == 0)
      Serial.println("STAGE 1: Stationary, audio OFF");

    if (stage == 1)
      Serial.println("STAGE 2: Stationary, audio ON");

    if (stage == 2)
      Serial.println("STAGE 3: Move the knee");

    previousStage = stage;
  }

  bool audioEnabled =
    stage == 1 ||
    (stage == 2 && elapsed % 3000 < 500);

  updateAudio(audioEnabled);

  if (millis() - lastSample >= 100) {
    lastSample = millis();

    imu::Vector<3> euler =
      bno->getVector(Adafruit_BNO055::VECTOR_EULER);

    int stretch = analogRead(STRETCH_PIN);

    if (stage == 0) audioOff.add(stretch);
    if (stage == 1) audioOn.add(stretch);

    Serial.print("X: ");
    Serial.print(euler.x(), 2);

    Serial.print(" | Y: ");
    Serial.print(euler.y(), 2);

    Serial.print(" | Z: ");
    Serial.print(euler.z(), 2);

    Serial.print(" | Stretch: ");
    Serial.print(stretch);

    Serial.print(" | Audio: ");
    Serial.println(audioEnabled ? "ON" : "OFF");
  }
}
