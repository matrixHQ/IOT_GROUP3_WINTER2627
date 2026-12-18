#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>

// GPIO pins according to the new wiring guide
#define STRETCH_PIN 34
#define VIBRATION_PIN 33
#define LED_PIN 32

#define SDA_PIN 21
#define SCL_PIN 22

// Proposed test thresholds
#define ANGLE_THRESHOLD 45.0
#define ANGLE_RELEASE 40.0

#define STRETCH_THRESHOLD 250
#define STRETCH_RELEASE 150

Adafruit_BNO055 bno28(55, 0x28);
Adafruit_BNO055 bno29(55, 0x29);
Adafruit_BNO055* bno = nullptr;

imu::Quaternion initialOrientation;

float baselineStretch = 0;
float filteredStretch = 0;

bool angleWarning = false;
bool stretchWarning = false;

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

  // Validate quaternion readings
  if (!isfinite(norm1) || !isfinite(norm2) ||
      norm1 < 0.001 || norm2 < 0.001) {
    return -1;
  }

  dot = fabs(dot / (norm1 * norm2));

  if (dot > 1.0)
    dot = 1.0;

  return 2.0 * acos(dot) * 180.0 / PI;
}

void setup() {
  Serial.begin(115200);

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(12);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  Serial.println("===== IT-6 START =====");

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

  Serial.println("Keep both sensors stationary.");
  Serial.println("Calibrating for approximately 6 seconds...");

  delay(3000);

  initialOrientation = bno->getQuat();

  // Collect baseline measurements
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
  Serial.println(baselineStretch + STRETCH_THRESHOLD);

  Serial.print("Stretch release below: ");
  Serial.println(baselineStretch + STRETCH_RELEASE);

  Serial.println("[PASS] Calibration completed");
  Serial.println("===== SYSTEM READY =====");
}

void loop() {
  unsigned long start = millis();

  imu::Quaternion q = bno->getQuat();
  float angle = calculateAngle(q);

  int rawStretch = readStretch();

  // Validate readings before filtering
  if (!isfinite(angle) || angle < 0 ||
      rawStretch == 0 || rawStretch == 4095) {

    digitalWrite(VIBRATION_PIN, LOW);
    digitalWrite(LED_PIN, LOW);

    Serial.println("[FAIL] Invalid sensor reading");

    delay(100);
    return;
  }

  // Exponential smoothing
  filteredStretch =
      0.3 * rawStretch + 0.7 * filteredStretch;

  // Updated for the reversed stretch voltage divider
  float stretchDifference =
      filteredStretch - baselineStretch;

  // Angle warning with hysteresis
  if (angle >= ANGLE_THRESHOLD) {
    angleWarning = true;
  }
  else if (angle <= ANGLE_RELEASE) {
    angleWarning = false;
  }

  // Stretch warning with hysteresis
  if (stretchDifference >= STRETCH_THRESHOLD) {
    stretchWarning = true;
  }
  else if (stretchDifference <= STRETCH_RELEASE) {
    stretchWarning = false;
  }

  // Combined warning
  bool warning = angleWarning || stretchWarning;

  digitalWrite(VIBRATION_PIN, warning ? HIGH : LOW);
  digitalWrite(LED_PIN, warning ? HIGH : LOW);

  Serial.print("Angle: ");
  Serial.print(angle, 2);

  Serial.print(" | Raw stretch: ");
  Serial.print(rawStretch);

  Serial.print(" | Filtered stretch: ");
  Serial.print(filteredStretch, 2);

  Serial.print(" | Stretch difference: ");
  Serial.print(stretchDifference, 2);

  Serial.print(" | Angle warning: ");
  Serial.print(angleWarning ? "YES" : "NO");

  Serial.print(" | Stretch warning: ");
  Serial.print(stretchWarning ? "YES" : "NO");

  Serial.print(" | Vibration: ");
  Serial.print(warning ? "ON" : "OFF");

  Serial.print(" | LED: ");
  Serial.println(warning ? "ON" : "OFF");

  unsigned long elapsed = millis() - start;

  if (elapsed < 100)
    delay(100 - elapsed);
}
