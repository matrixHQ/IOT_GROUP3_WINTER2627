#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP_I2S.h> // Arduino-ESP32 core 3.x

// ---- Pin Assignments ----
static const int I2S_DIN_PIN  = 25; // D25 -> MAX98357A DIN
static const int I2S_BCLK_PIN = 26; // D26 -> MAX98357A BCLK
static const int I2S_LRC_PIN  = 27; // D27 -> MAX98357A LRC
static const int I2C_SDA_PIN  = 21; // D21
static const int I2C_SCL_PIN  = 22; // D22

// ---- Expected I2C Addresses ----
static const uint8_t IMU1_ADDR = 0x29; // ADR -> 3V3
static const uint8_t IMU2_ADDR = 0x28; // ADR -> GND

// ---- BNO055 Registers (Page 0) ----
static const uint8_t REG_CHIP_ID    = 0x00; // expect 0xA0
static const uint8_t REG_EULER_H_L  = 0x1A; // 6 bytes: H, R, P (1/16 deg LSB)
static const uint8_t REG_CALIB_STAT = 0x35;
static const uint8_t REG_SYS_ERR    = 0x3A;
static const uint8_t REG_OPR_MODE   = 0x3D; // expect 0x08 (IMUPLUS), 0x00 = CONFIG_MODE

// ---- Soft Audio Tuning ----
static const uint32_t SAMPLE_RATE     = 16000;
static const int16_t  CHIME_AMPLITUDE = 1200; // gentle (~3.7% full scale)
static const double   TWO_PI_D        = 6.283185307179586;

I2SClass i2s;
Adafruit_BNO055 bno1(55, IMU1_ADDR);
Adafruit_BNO055 bno2(56, IMU2_ADDR);

bool i2sOk  = false;
bool imu1Ok = false;
bool imu2Ok = false;
bool slowI2C = false;
unsigned long lastPrintMs = 0;

// -------------------------------------------------------
// Soft Speaker Output
// -------------------------------------------------------
void playSilenceMs(uint32_t durationMs) {
  if (!i2sOk) return;
  const uint32_t totalFrames = (SAMPLE_RATE * durationMs) / 1000;
  const size_t CHUNK_FRAMES  = 64;
  int16_t zeros[CHUNK_FRAMES * 2] = {0};

  uint32_t frameIdx = 0;
  while (frameIdx < totalFrames) {
    size_t count = (totalFrames - frameIdx < CHUNK_FRAMES) ? (totalFrames - frameIdx) : CHUNK_FRAMES;
    i2s.write((const uint8_t *)zeros, count * 2 * sizeof(int16_t));
    frameIdx += count;
  }
}

void playSoftTone(float freqHz, uint32_t durationMs) {
  if (!i2sOk) return;

  const uint32_t totalFrames   = (SAMPLE_RATE * durationMs) / 1000;
  const uint32_t rawFadeIn     = (SAMPLE_RATE * 60) / 1000;
  const uint32_t rawFadeOut    = (SAMPLE_RATE * 140) / 1000;
  const uint32_t fadeInFrames  = (totalFrames / 4 < rawFadeIn)  ? (totalFrames / 4) : rawFadeIn;
  const uint32_t fadeOutFrames = (totalFrames / 2 < rawFadeOut) ? (totalFrames / 2) : rawFadeOut;

  const size_t CHUNK_FRAMES = 64;
  int16_t buf[CHUNK_FRAMES * 2];
  double phase = 0.0;
  const double phaseInc = (TWO_PI_D * freqHz) / SAMPLE_RATE;

  uint32_t frameIdx = 0;
  while (frameIdx < totalFrames) {
    size_t count = (totalFrames - frameIdx < CHUNK_FRAMES) ? (totalFrames - frameIdx) : CHUNK_FRAMES;
    for (size_t i = 0; i < count; i++, frameIdx++) {
      float env = 1.0f;
      if (fadeInFrames > 0 && frameIdx < fadeInFrames) {
        env = 0.5f * (1.0f - cosf(PI * (float)frameIdx / (float)fadeInFrames));
      } else if (fadeOutFrames > 0 && frameIdx >= totalFrames - fadeOutFrames) {
        env = 0.5f * (1.0f - cosf(PI * (float)(totalFrames - 1 - frameIdx) / (float)fadeOutFrames));
      }
      int16_t sample = (int16_t)(sin(phase) * CHIME_AMPLITUDE * env);
      buf[i * 2]     = sample;
      buf[i * 2 + 1] = sample;
      phase += phaseInc;
      if (phase >= TWO_PI_D) phase -= TWO_PI_D;
    }
    i2s.write((const uint8_t *)buf, count * 2 * sizeof(int16_t));
  }
}

void playSoftSpeakerCheck() {
  if (!i2sOk) {
    Serial.println("  -> Skipped — I2S init failed.");
    return;
  }
  Serial.println("  -> Playing soft chime (C4 -> E4 -> G4)...");
  playSilenceMs(40);
  playSoftTone(261.63f, 240);
  playSilenceMs(40);
  playSoftTone(329.63f, 240);
  playSilenceMs(40);
  playSoftTone(392.00f, 340);
  playSilenceMs(150);
}

// -------------------------------------------------------
// Raw Wire Register Reads (no silent failure)
// -------------------------------------------------------
bool readBnoRegs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len,
                 uint8_t &txErr, size_t &got) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  txErr = Wire.endTransmission(true); // send STOP before reading
  if (txErr != 0) {
    got = 0;
    return false;
  }
  got = Wire.requestFrom(addr, len, true);
  if (got != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

void scanI2CBus(bool &found28, bool &found29) {
  found28 = false;
  found29 = false;
  int foundCount = 0;
  int errCount   = 0;

  Serial.printf("\n[2/3] Scanning I2C (SDA=D21, SCL=D22, %s)...\n",
                slowI2C ? "50 kHz" : "100 kHz");
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission(true);
    if (err == 0) {
      Serial.printf("  -> Found 0x%02X", addr);
      if (addr == IMU1_ADDR) { found29 = true; Serial.print(" (IMU #1)"); }
      if (addr == IMU2_ADDR) { found28 = true; Serial.print(" (IMU #2)"); }
      Serial.println();
      foundCount++;
    } else if (err == 4 || err == 5) {
      errCount++;
    }
  }
  Serial.printf("  -> Total: %d | Bus/timeout errs: %d\n", foundCount, errCount);
}

bool initSingleImu(Adafruit_BNO055 &imu, uint8_t addr, const char *label, bool present) {
  if (!present) {
    Serial.printf("  -> %s (0x%02X): FAIL (no ACK)\n", label, addr);
    return false;
  }
  if (!imu.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.printf("  -> %s (0x%02X): FAIL (begin failed)\n", label, addr);
    return false;
  }
  delay(100);
  Serial.printf("  -> %s (0x%02X): PASS (IMUPLUS)\n", label, addr);
  return true;
}

void printImuDiag(uint8_t addr, const char *label) {
  uint8_t chipId = 0, mode = 0, sysErr = 0, cal = 0, eul[6] = {0};
  uint8_t txErr = 0;
  size_t  got = 0;

  if (!readBnoRegs(addr, REG_CHIP_ID, &chipId, 1, txErr, got)) {
    Serial.printf("%s(0x%02X): ID_FAIL(tx=%u got=%u)  ", label, addr, txErr, (unsigned)got);
    return;
  }
  if (!readBnoRegs(addr, REG_OPR_MODE, &mode, 1, txErr, got)) {
    Serial.printf("%s(0x%02X): MODE_FAIL(tx=%u got=%u)  ", label, addr, txErr, (unsigned)got);
    return;
  }
  if (!readBnoRegs(addr, REG_SYS_ERR, &sysErr, 1, txErr, got)) {
    Serial.printf("%s(0x%02X): ERR_FAIL(tx=%u got=%u)  ", label, addr, txErr, (unsigned)got);
    return;
  }
  if (!readBnoRegs(addr, REG_EULER_H_L, eul, 6, txErr, got)) {
    Serial.printf("%s(0x%02X): EUL_FAIL(tx=%u got=%u ID=0x%02X MODE=0x%02X)  ",
                  label, addr, txErr, (unsigned)got, chipId, mode);
    return;
  }
  bool calOk = readBnoRegs(addr, REG_CALIB_STAT, &cal, 1, txErr, got);

  int16_t rawH = (int16_t)((uint16_t)eul[0] | ((uint16_t)eul[1] << 8));
  int16_t rawR = (int16_t)((uint16_t)eul[2] | ((uint16_t)eul[3] << 8));
  int16_t rawP = (int16_t)((uint16_t)eul[4] | ((uint16_t)eul[5] << 8));

  uint8_t g = calOk ? ((cal >> 4) & 0x03) : 9;
  uint8_t a = calOk ? ((cal >> 2) & 0x03) : 9;

  Serial.printf("%s(0x%02X): ID=0x%02X M=0x%02X E=0x%02X H=%6.1f R=%6.1f P=%6.1f [G:%u A:%u]  ",
                label, addr, chipId, mode, sysErr,
                rawH / 16.0f, rawR / 16.0f, rawP / 16.0f, g, a);
}

// -------------------------------------------------------
// Main Setup & Loop
// -------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(800);

  Serial.println("\n===== KNEETWORK SPEAKER-FIRST + RAW I2C DIAG =====");
  Serial.println("Commands: 's' (speaker) | 'i' (scan) | '5' (toggle 50/100 kHz)");

  // 1. Speaker first
  Serial.println("\n[1/3] Initializing I2S speaker (D25/D26/D27)...");
  i2s.setPins(I2S_BCLK_PIN, I2S_LRC_PIN, I2S_DIN_PIN);
  i2sOk = i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  Serial.printf("  -> I2S init: %s\n", i2sOk ? "PASS" : "FAIL");
  playSoftSpeakerCheck();
  Serial.flush();
  delay(150);

  // 2. I2C with extended timeout for BNO055 clock stretching
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setTimeOut(150);
  Wire.setClock(100000);
  delay(200);

  bool found28 = false, found29 = false;
  scanI2CBus(found28, found29);

  // 3. Init both IMUs
  Serial.println("\n[3/3] Initializing BNO055 IMUs...");
  imu1Ok = initSingleImu(bno1, IMU1_ADDR, "IMU #1", found29);
  delay(100);
  imu2Ok = initSingleImu(bno2, IMU2_ADDR, "IMU #2", found28);

  Serial.printf("\nSUMMARY: I2S=%s | IMU#1(0x29)=%s | IMU#2(0x28)=%s\n",
                i2sOk ? "PASS" : "FAIL", imu1Ok ? "PASS" : "FAIL", imu2Ok ? "PASS" : "FAIL");
  Serial.println("Expect: ID=0xA0 M=0x08 E=0x00 (M=0x00 means the chip reset to CONFIG_MODE).\n");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') {
      playSoftSpeakerCheck();
    } else if (c == 'i' || c == 'I') {
      bool f28 = false, f29 = false;
      scanI2CBus(f28, f29);
    } else if (c == '5') {
      slowI2C = !slowI2C;
      Wire.setClock(slowI2C ? 50000 : 100000);
      Serial.printf("\n[I2C] Clock set to %s\n", slowI2C ? "50 kHz" : "100 kHz");
    }
  }

  if (millis() - lastPrintMs >= 500) {
    lastPrintMs = millis();
    if (imu1Ok) printImuDiag(IMU1_ADDR, "IMU1");
    else        Serial.print("IMU1(0x29): OFF  ");

    delay(15); // spacing between the two BNO055s

    if (imu2Ok) printImuDiag(IMU2_ADDR, "IMU2");
    else        Serial.print("IMU2(0x28): OFF");
    Serial.println();
  }
}
