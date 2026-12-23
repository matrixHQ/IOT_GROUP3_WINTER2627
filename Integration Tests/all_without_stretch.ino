#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <driver/i2s.h>
#include <math.h>

// Hardware configuration
#define SDA_PIN 21
#define SCL_PIN 22

#define VIBRATION_PIN 33
#define LED_PIN 32

#define I2S_DIN 25
#define I2S_BCLK 26
#define I2S_LRC 27

// Both IMUs
Adafruit_BNO055 imu1(55, 0x29);
Adafruit_BNO055 imu2(56, 0x28);

bool ready1 = false;
bool ready2 = false;

bool audioReady = false;
bool speakerOn = false;
bool vibrationOn = false;
bool ledOn = false;
bool finished = false;

// Test configuration
const int NUM_PHASES = 8;

const unsigned long PHASE_DURATION = 10000;
const unsigned long SAMPLE_INTERVAL = 500;
const unsigned long TEST_DURATION = 80000;

unsigned long testStart;
unsigned long lastSample = 0;

int currentPhase = -1;

const char* phaseNames[NUM_PHASES] = {
  "IMUS_ONLY",
  "IMUS_AND_VIBRATION",
  "RECOVERY_1",
  "IMUS_AND_LED",
  "RECOVERY_2",
  "I2S_INITIALIZATION",
  "IMUS_AND_SPEAKER",
  "ALL_COMPONENTS"
};

// Audio configuration
const int SAMPLE_RATE = 16000;
const int FREQUENCY = 1000;
const int AMPLITUDE = 4000;
const int BUFFER_SIZE = 128;

int16_t toneBuffer[BUFFER_SIZE * 2];
int16_t silentBuffer[BUFFER_SIZE * 2] = {0};

// Statistics
unsigned long samples[NUM_PHASES] = {0};

unsigned long imu1Valid[NUM_PHASES] = {0};
unsigned long imu1Invalid[NUM_PHASES] = {0};

unsigned long imu2Valid[NUM_PHASES] = {0};
unsigned long imu2Invalid[NUM_PHASES] = {0};

unsigned long audioErrors = 0;

// ==========================================
// Initialize speaker
// Called ONLY during phase 6
// ==========================================

bool setupAudio() {

  Serial.println("# Initializing I2S...");

  i2s_config_t config = {};

  config.mode = (i2s_mode_t)(
    I2S_MODE_MASTER | I2S_MODE_TX
  );

  config.sample_rate = SAMPLE_RATE;
  config.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  config.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  config.communication_format = I2S_COMM_FORMAT_STAND_I2S;

  config.intr_alloc_flags = 0;
  config.dma_buf_count = 4;
  config.dma_buf_len = BUFFER_SIZE;
  config.use_apll = false;
  config.tx_desc_auto_clear = true;

  i2s_pin_config_t pins = {};

  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK;
  pins.ws_io_num = I2S_LRC;
  pins.data_out_num = I2S_DIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;

  esp_err_t result = i2s_driver_install(
    I2S_NUM_0,
    &config,
    0,
    NULL
  );

  if (result != ESP_OK) {
    Serial.println("# I2S installation FAILED");
    return false;
  }

  result = i2s_set_pin(I2S_NUM_0, &pins);

  if (result != ESP_OK) {
    Serial.println("# I2S pin configuration FAILED");
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }

  for (int i = 0; i < BUFFER_SIZE; i++) {

    int16_t sample = AMPLITUDE *
      sin(2.0 * PI * FREQUENCY * i / SAMPLE_RATE);

    toneBuffer[2 * i] = sample;
    toneBuffer[2 * i + 1] = sample;
  }

  i2s_zero_dma_buffer(I2S_NUM_0);

  Serial.println("# I2S initialization SUCCESS");

  return true;
}

// ==========================================
// Audio processing
// No background FreeRTOS task
// ==========================================

void processAudio() {

  if (!audioReady) {
    return;
  }

  int16_t* buffer =
    speakerOn ? toneBuffer : silentBuffer;

  size_t bytesWritten = 0;

  esp_err_t result = i2s_write(
    I2S_NUM_0,
    buffer,
    sizeof(toneBuffer),
    &bytesWritten,
    0
  );

  if (result != ESP_OK &&
      result != ESP_ERR_TIMEOUT) {

    audioErrors++;
  }
}

// ==========================================
// IMU measurement
// Same reading operations as successful test
// ==========================================

void printIMU(Adafruit_BNO055 &sensor) {

  imu::Vector<3> euler =
    sensor.getVector(
      Adafruit_BNO055::VECTOR_EULER
    );

  imu::Quaternion q = sensor.getQuat();

  Serial.print("X: ");
  Serial.print(euler.x());

  Serial.print(" Y: ");
  Serial.print(euler.y());

  Serial.print(" Z: ");
  Serial.print(euler.z());

  Serial.print(" | Quaternion: ");

  Serial.print(q.w(), 4);
  Serial.print(", ");

  Serial.print(q.x(), 4);
  Serial.print(", ");

  Serial.print(q.y(), 4);
  Serial.print(", ");

  Serial.print(q.z(), 4);

  // Validate existing measurements.
  // No additional I2C operations.

  float norm = sqrt(
    q.w() * q.w() +
    q.x() * q.x() +
    q.y() * q.y() +
    q.z() * q.z()
  );

  bool valid =
    isfinite(euler.x()) &&
    isfinite(euler.y()) &&
    isfinite(euler.z()) &&
    isfinite(norm) &&
    norm >= 0.95 &&
    norm <= 1.05;

  Serial.print(" | Norm: ");
  Serial.print(norm, 4);

  Serial.print(" | Status: ");
  Serial.println(valid ? "OK" : "INVALID_READING");

  if (&sensor == &imu1) {

    if (valid) {
      imu1Valid[currentPhase]++;
    } else {
      imu1Invalid[currentPhase]++;
    }

  } else {

    if (valid) {
      imu2Valid[currentPhase]++;
    } else {
      imu2Invalid[currentPhase]++;
    }
  }
}

// ==========================================
// Output control
// ==========================================

void setOutputs(bool vibration,
                bool speaker,
                bool led) {

  vibrationOn = vibration;
  speakerOn = speaker && audioReady;
  ledOn = led;

  digitalWrite(
    VIBRATION_PIN,
    vibrationOn ? HIGH : LOW
  );

  digitalWrite(
    LED_PIN,
    ledOn ? HIGH : LOW
  );
}

// ==========================================
// Phase control
// ==========================================

void setPhase(int phase) {

  setOutputs(false, false, false);

  Serial.println();
  Serial.println("============================");

  Serial.print("PHASE ");
  Serial.print(phase + 1);
  Serial.print(": ");
  Serial.println(phaseNames[phase]);

  Serial.println("============================");

  switch (phase) {

    case 0:

      Serial.println(
        "Both IMUs only. Move each IMU."
      );

      break;

    case 1:

      setOutputs(true, false, false);

      Serial.println(
        "Vibration ON. Keep IMUs stationary."
      );

      break;

    case 2:

      Serial.println(
        "Vibration OFF. Move each IMU."
      );

      break;

    case 3:

      setOutputs(false, false, true);

      Serial.println(
        "LED ON. Check both IMUs."
      );

      break;

    case 4:

      Serial.println(
        "LED OFF. Move each IMU."
      );

      break;

    case 5:

      // Initialize I2S for the first time.
      audioReady = setupAudio();

      if (audioReady) {
        Serial.println(
          "I2S initialized. Speaker silent."
        );
      } else {
        Serial.println(
          "I2S initialization failed."
        );
      }

      break;

    case 6:

      setOutputs(false, true, false);

      Serial.println(
        "Speaker phase. Check both IMUs."
      );

      break;

    case 7:

      setOutputs(true, true, true);

      Serial.println(
        "ALL COMPONENTS phase. Move both IMUs."
      );

      break;
  }

  Serial.print("Vibration command: ");
  Serial.println(vibrationOn ? "ON" : "OFF");

  Serial.print("Speaker command: ");
  Serial.println(speakerOn ? "ON" : "OFF");

  Serial.print("LED command: ");
  Serial.println(ledOn ? "ON" : "OFF");

  Serial.print("I2S initialized: ");
  Serial.println(audioReady ? "YES" : "NO");
}

// ==========================================
// Collect measurements
// ==========================================

void collectSample(unsigned long elapsed) {

  samples[currentPhase]++;

  Serial.print("Time: ");
  Serial.print(elapsed);
  Serial.println(" ms");

  if (ready1) {

    Serial.print("IMU1 | ");
    printIMU(imu1);

  } else {

    Serial.println("IMU1 | NOT_INITIALIZED");
    imu1Invalid[currentPhase]++;
  }

  if (ready2) {

    Serial.print("IMU2 | ");
    printIMU(imu2);

  } else {

    Serial.println("IMU2 | NOT_INITIALIZED");
    imu2Invalid[currentPhase]++;
  }

  Serial.println("----------------------------");
}

// ==========================================
// Final statistical report
// ==========================================

void printSummary() {

  Serial.println();
  Serial.println("============================");
  Serial.println("INTEGRATION TEST SUMMARY");
  Serial.println("============================");

  Serial.println(
    "Phase,Name,Samples,"
    "IMU1_Valid,IMU1_Invalid,"
    "IMU2_Valid,IMU2_Invalid"
  );

  unsigned long totalSamples = 0;
  unsigned long totalInvalid1 = 0;
  unsigned long totalInvalid2 = 0;

  bool allPhasesSampled = true;

  for (int i = 0; i < NUM_PHASES; i++) {

    Serial.print(i + 1);
    Serial.print(",");

    Serial.print(phaseNames[i]);
    Serial.print(",");

    Serial.print(samples[i]);
    Serial.print(",");

    Serial.print(imu1Valid[i]);
    Serial.print(",");

    Serial.print(imu1Invalid[i]);
    Serial.print(",");

    Serial.print(imu2Valid[i]);
    Serial.print(",");

    Serial.println(imu2Invalid[i]);

    totalSamples += samples[i];
    totalInvalid1 += imu1Invalid[i];
    totalInvalid2 += imu2Invalid[i];

    if (samples[i] == 0) {
      allPhasesSampled = false;
    }
  }

  Serial.println();

  Serial.print("Total samples: ");
  Serial.println(totalSamples);

  Serial.print("IMU1 invalid samples: ");
  Serial.println(totalInvalid1);

  Serial.print("IMU2 invalid samples: ");
  Serial.println(totalInvalid2);

  Serial.print("IMU1 data integrity: ");

  Serial.println(
    allPhasesSampled && totalInvalid1 == 0
    ? "PASS" : "FAIL"
  );

  Serial.print("IMU2 data integrity: ");

  Serial.println(
    allPhasesSampled && totalInvalid2 == 0
    ? "PASS" : "FAIL"
  );

  Serial.print("I2S initialization: ");
  Serial.println(audioReady ? "PASS" : "FAIL");

  Serial.print("Audio write errors: ");
  Serial.println(audioErrors);

  Serial.println(
    "Motor, LED and speaker require physical verification."
  );

  Serial.println("TEST COMPLETED");
}

// ==========================================
// Setup
// Same initialization as successful IMU test
// ==========================================

void setup() {

  Serial.begin(115200);

  pinMode(33, OUTPUT);
  pinMode(32, OUTPUT);

  digitalWrite(33, LOW);
  digitalWrite(32, LOW);

  Wire.begin(21, 22);
  Wire.setClock(100000);

  delay(1000);

  ready1 = imu1.begin();
  ready2 = imu2.begin();

  Serial.print("IMU1: ");
  Serial.println(ready1 ? "OK" : "FAILED");

  Serial.print("IMU2: ");
  Serial.println(ready2 ? "OK" : "FAILED");

  delay(2000);

  // No I2S initialization here.
  // No background audio task.
  // No stretch sensor.
  // No additional I2C address checks.

  Serial.println();
  Serial.println("KNEETWORK INTEGRATION TEST");
  Serial.println("Duration: 80 seconds");
  Serial.println("TEST STARTED");

  testStart = millis();
}

// ==========================================
// Main loop
// ==========================================

void loop() {

  if (finished) {
    delay(100);
    return;
  }

  unsigned long elapsed =
    millis() - testStart;

  if (elapsed >= TEST_DURATION) {

    setOutputs(false, false, false);

    if (audioReady) {
      i2s_zero_dma_buffer(I2S_NUM_0);
      i2s_stop(I2S_NUM_0);
    }

    printSummary();

    finished = true;
    return;
  }

  int phase = elapsed / PHASE_DURATION;

  if (phase != currentPhase) {

    currentPhase = phase;
    setPhase(phase);
  }

  processAudio();

  if (elapsed - lastSample >= SAMPLE_INTERVAL) {

    lastSample = elapsed;
    collectSample(elapsed);
  }

  delay(1);
}
