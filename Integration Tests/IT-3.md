#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>

// BNO055 possible I2C addresses
Adafruit_BNO055 bno28(55, 0x28);
Adafruit_BNO055 bno29(55, 0x29);
Adafruit_BNO055* bno = nullptr;

// GPIO pins according to the new wiring guide
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int STRETCH_PIN = 34;
const int VIBRATION_PIN = 33;

// Angle thresholds
const float WARNING_ANGLE = 30.0;
const float SAFE_ANGLE = 25.0;

// Stretch thresholds for the reversed voltage divider
const int STRETCH_THRESHOLD = 2195;
const int STRETCH_TOLERANCE = 150;

const int STRETCH_WARNING =
    STRETCH_THRESHOLD + STRETCH_TOLERANCE;

const int STRETCH_SAFE =
    STRETCH_THRESHOLD - STRETCH_TOLERANCE;

// Number of samples for noise reduction
const int NUM_SAMPLES = 20;

// System states
bool overAngle = false;
bool overStretch = false;
bool vibrating = false;

imu::Quaternion initialOrientation;

unsigned long testStartTime;

// Read and average stretch sensor measurements
int readStretchSensor() {
  long sum = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    sum += analogRead(STRETCH_PIN);
    delay(2);
  }

  return sum / NUM_SAMPLES;
}

void setup() {
  Serial.begin(115200);

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);

  analogReadResolution(12);

  digitalWrite(VIBRATION_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  delay(1000);

  // Automatically detect BNO055 address
  if (bno29.begin()) {
    bno = &bno29;
    Serial.println("BNO055 detected at 0x29");
  }
  else if (bno28.begin()) {
    bno = &bno28;
    Serial.println("BNO055 detected at 0x28");
  }
  else {
    while (true) {
      Serial.println("BNO055 not detected!");
      delay(1000);
    }
  }

  Serial.println("Keep both sensors stationary for 6 seconds...");
  delay(6000);

  // Save initial orientation
  initialOrientation = bno->getQuat();

  Serial.println("===== SYSTEM READY =====");
  Serial.println("===== IT-03 STARTED =====");

  Serial.print("Stretch warning threshold: ");
  Serial.println(STRETCH_WARNING);

  Serial.print("Stretch safe threshold: ");
  Serial.println(STRETCH_SAFE);

  testStartTime = millis();
}

void loop() {
  unsigned long startTime = millis();

  // Read BNO055 orientation
  sensors_event_t event;
  bno->getEvent(&event);

  imu::Quaternion current = bno->getQuat();

  // Read filtered stretch sensor measurement
  int stretch = readStretchSensor();

  // Calculate relative rotation
  float dot =
      initialOrientation.w() * current.w() +
      initialOrientation.x() * current.x() +
      initialOrientation.y() * current.y() +
      initialOrientation.z() * current.z();

  float norm1 = sqrt(
      initialOrientation.w() * initialOrientation.w() +
      initialOrientation.x() * initialOrientation.x() +
      initialOrientation.y() * initialOrientation.y() +
      initialOrientation.z() * initialOrientation.z());

  float norm2 = sqrt(
      current.w() * current.w() +
      current.x() * current.x() +
      current.y() * current.y() +
      current.z() * current.z());

  // Validate orientation readings
  bool orientationValid =
      isfinite(norm1) && isfinite(norm2) &&
      norm1 >= 0.5 && norm2 >= 0.5;

  float angle = 0.0;

  if (orientationValid) {
    dot = fabs(dot / (norm1 * norm2));
    dot = constrain(dot, 0.0f, 1.0f);

    angle = 2.0 * acos(dot) * 180.0 / PI;

    // Angle warning with hysteresis
    if (angle >= WARNING_ANGLE) {
      overAngle = true;
    }
    else if (angle <= SAFE_ANGLE) {
      overAngle = false;
    }
  }

  // Updated stretch warning logic
  // for the reversed voltage divider
  if (stretch >= STRETCH_WARNING) {
    overStretch = true;
  }
  else if (stretch <= STRETCH_SAFE) {
    overStretch = false;
  }

  // Activate vibration if either warning is active
  vibrating = overAngle || overStretch;

  digitalWrite(
      VIBRATION_PIN,
      vibrating ? HIGH : LOW
  );

  // Print test results
  Serial.print("Time_ms:");
  Serial.print(millis() - testStartTime);

  Serial.print("\tX:");
  Serial.print(event.orientation.x);

  Serial.print("\tY:");
  Serial.print(event.orientation.y);

  Serial.print("\tZ:");
  Serial.print(event.orientation.z);

  Serial.print("\tAngle:");

  if (orientationValid) {
    Serial.print(angle);
  }
  else {
    Serial.print("INVALID");
  }

  Serial.print("\tStretch:");
  Serial.print(stretch);

  Serial.print("\tOverAngle:");
  Serial.print(overAngle ? "YES" : "NO");

  Serial.print("\tOverStretch:");
  Serial.print(overStretch ? "YES" : "NO");

  Serial.print("\tVibration:");
  Serial.println(vibrating ? "ON" : "OFF");

  // Maintain approximately 100 ms sampling interval
  unsigned long elapsed = millis() - startTime;

  if (elapsed < 100) {
    delay(100 - elapsed);
  }
}
