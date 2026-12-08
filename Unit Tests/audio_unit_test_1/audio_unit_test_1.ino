#include <ESP_I2S.h>
#include <math.h>

I2SClass i2s;

const int DIN = 25;
const int BCLK = 26;
const int LRC = 27;
const int SAMPLE_RATE = 16000;

void playTone(int frequency, int duration, float volume) {
  int samples = SAMPLE_RATE * duration / 1000;

  for (int i = 0; i < samples; i++) {
    int16_t sample = 32767 * volume *
      sin(2.0 * PI * frequency * i / SAMPLE_RATE);

    int16_t frame[2] = {sample, sample};
    i2s.write((uint8_t*)frame, sizeof(frame));
  }
}

void silence(int duration) {
  int16_t frame[2] = {0, 0};

  for (int i = 0; i < SAMPLE_RATE * duration / 1000; i++) {
    i2s.write((uint8_t*)frame, sizeof(frame));
  }
}

void setup() {
  Serial.begin(115200);

  i2s.setPins(BCLK, LRC, DIN);

  if (!i2s.begin(I2S_MODE_STD,
                 SAMPLE_RATE,
                 I2S_DATA_BIT_WIDTH_16BIT,
                 I2S_SLOT_MODE_STEREO)) {
    Serial.println("I2S initialization FAILED");

    while (true) {
      delay(1000);
    }
  }

  Serial.println("Speaker test started!");
}

void loop() {
  Serial.println("TEST 1: Frequency");

  playTone(440, 1000, 0.1);
  silence(500);
  playTone(880, 1000, 0.1);
  silence(500);
  playTone(1500, 1000, 0.1);
  silence(2000);

  Serial.println("TEST 2: Volume");

  playTone(800, 1000, 0.05);
  silence(500);
  playTone(800, 1000, 0.10);
  silence(500);
  playTone(800, 1000, 0.20);
  silence(2000);

  Serial.println("TEST 3: Warning alert");

  for (int i = 0; i < 5; i++) {
    playTone(1200, 200, 0.1);
    silence(200);
  }

  Serial.println("Test sequence completed");
  silence(5000);
}