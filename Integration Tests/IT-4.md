#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>

Adafruit_BNO055 bno(55, 0x29);

// GPIO pins according to the new wiring guide
const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int STRETCH_PIN = 34;
const int VIBRATION_PIN = 33;

// Test configuration
const int NUM_SAMPLES = 20;
const unsigned long PHASE_DURATION = 10000;
const unsigned long TEST_DURATION = 60000;
const unsigned long SAMPLE_INTERVAL = 100;

unsigned long testStart;

imu::Quaternion initialOrientation;

// Statistics for OFF and ON measurements
struct Statistics {
  unsigned long count = 0;

  double angleSum = 0;
  double angleSquaredSum = 0;
  float maxAngle = 0;

  double stretchSum = 0;
  double stretchSquaredSum = 0;

  int minStretch = 4095;
  int maxStretch = 0;

  unsigned long saturatedSamples = 0;
};

Statistics offStats;
Statistics onStats;

unsigned long invalidReadings = 0;

// Read stretch sensor with averaging
int readStretchSensor(int &saturated) {
  long sum = 0;
  saturated = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int raw = analogRead(STRETCH_PIN);

    if (raw == 4095 || raw == 0) {
      saturated++;
    }

    sum += raw;
    delay(2);
  }

  return sum / NUM_SAMPLES;
}

// Calculate relative rotation
float calculateAngle(imu::Quaternion current) {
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

  if (!isfinite(norm1) || !isfinite(norm2) ||
      norm1 < 0.5 || norm2 < 0.5) {
    return NAN;
  }

  dot = fabs(dot / (norm1 * norm2));
  dot = constrain(dot, 0.0f, 1.0f);

  return 2.0 * acos(dot) * 180.0 / PI;
}

// Store measurements
void updateStats(Statistics &s, float angle,
                 int stretch, int saturated) {
  s.count++;

  s.angleSum += angle;
  s.angleSquaredSum += angle * angle;

  if (angle > s.maxAngle) {
    s.maxAngle = angle;
  }

  s.stretchSum += stretch;
  s.stretchSquaredSum += (double)stretch * stretch;

  if (stretch < s.minStretch) {
    s.minStretch = stretch;
  }

  if (stretch > s.maxStretch) {
    s.maxStretch = stretch;
  }

  s.saturatedSamples += saturated;
}

// Print statistical summary
void printStats(const char* name, Statistics &s) {
  Serial.println();
  Serial.println(name);

  if (s.count == 0) {
    Serial.println("No valid measurements");
    return;
  }

  double meanAngle = s.angleSum / s.count;

  double angleVariance =
      s.angleSquaredSum / s.count -
      meanAngle * meanAngle;

  double angleSD = sqrt(max(0.0, angleVariance));

  double meanStretch = s.stretchSum / s.count;

  double stretchVariance =
      s.stretchSquaredSum / s.count -
      meanStretch * meanStretch;

  double stretchSD =
      sqrt(max(0.0, stretchVariance));

  Serial.print("Samples: ");
  Serial.println(s.count);

  Serial.print("Mean relative angle: ");
  Serial.println(meanAngle, 3);

  Serial.print("Angle standard deviation: ");
  Serial.println(angleSD, 3);

  Serial.print("Maximum relative angle: ");
  Serial.println(s.maxAngle, 3);

  Serial.print("Mean stretch: ");
  Serial.println(meanStretch, 2);

  Serial.print("Stretch standard deviation: ");
  Serial.println(stretchSD, 2);

  Serial.print("Minimum stretch: ");
  Serial.println(s.minStretch);

  Serial.print("Maximum stretch: ");
  Serial.println(s.maxStretch);

  Serial.print("Saturated raw ADC samples: ");
  Serial.println(s.saturatedSamples);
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

  if (!bno.begin()) {
    while (true) {
      Serial.println("BNO055 not detected!");
      delay(1000);
    }
  }

  Serial.println("BNO055 detected at 0x29");
  Serial.println("Keep both sensors stationary for 6 seconds!");

  delay(6000);

  initialOrientation = bno.getQuat();

  Serial.println("===== SYSTEM READY =====");
  Serial.println("===== IT-04 STARTED =====");

  testStart = millis();
}

void loop() {
  unsigned long sampleStart = millis();
  unsigned long elapsed = sampleStart - testStart;

  // Finish after 60 seconds
  if (elapsed >= TEST_DURATION) {
    digitalWrite(VIBRATION_PIN, LOW);

    Serial.println();
    Serial.println("===== IT-04 FINAL RESULTS =====");

    printStats("VIBRATION OFF", offStats);
    printStats("VIBRATION ON", onStats);

    Serial.print("Invalid orientation readings: ");
    Serial.println(invalidReadings);

    Serial.println("===== TEST COMPLETED =====");

    // Stop collecting measurements
    while (true) {
      delay(1000);
    }
  }

  // Alternate vibration every 10 seconds
  int phase = elapsed / PHASE_DURATION;

  bool vibrating = (phase % 2 == 1);

  digitalWrite(
      VIBRATION_PIN,
      vibrating ? HIGH : LOW
  );

  // Read both sensors
  sensors_event_t event;
  bno.getEvent(&event);

  imu::Quaternion current = bno.getQuat();

  float angle = calculateAngle(current);

  int saturated = 0;
  int stretch = readStretchSensor(saturated);

  // Store valid measurements
  if (isfinite(angle)) {
    if (vibrating) {
      updateStats(onStats, angle, stretch, saturated);
    }
    else {
      updateStats(offStats, angle, stretch, saturated);
    }
  }
  else {
    invalidReadings++;
  }

  // Print measurements
  Serial.print("Time_ms:");
  Serial.print(elapsed);

  Serial.print("\tPhase:");
  Serial.print(phase + 1);

  Serial.print("\tX:");
  Serial.print(event.orientation.x);

  Serial.print("\tY:");
  Serial.print(event.orientation.y);

  Serial.print("\tZ:");
  Serial.print(event.orientation.z);

  Serial.print("\tAngle:");
  Serial.print(angle);

  Serial.print("\tStretch:");
  Serial.print(stretch);

  Serial.print("\tSaturated:");
  Serial.print(saturated);

  Serial.print("\tVibration:");
  Serial.println(vibrating ? "ON" : "OFF");

  unsigned long processingTime = millis() - sampleStart;

  if (processingTime < SAMPLE_INTERVAL) {
    delay(SAMPLE_INTERVAL - processingTime);
  }
}
