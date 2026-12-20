#include <Arduino.h>
#include <math.h>

// GPIO pins — updated according to the Kneetwork wiring guide
const int STRETCH_PIN = 34;
const int VIBRATION_PIN = 33; // GPIO 25 is reserved for the I2S speaker

// Test configuration
const int NUM_SAMPLES = 20;
const int NUM_PHASES = 7;

const unsigned long PHASE_DURATION = 10000;
const unsigned long TEST_DURATION = NUM_PHASES * PHASE_DURATION;
const unsigned long SAMPLE_INTERVAL = 100;

unsigned long testStart;

struct Statistics {
  unsigned long count = 0;
  double sum = 0;
  double squaredSum = 0;

  int minValue = 4095;
  int maxValue = 0;

  unsigned long saturated = 0;
};

Statistics phaseStats[NUM_PHASES];
Statistics offStats;
Statistics onStats;

// Read stretch sensor
int readStretchSensor(int &saturated) {
  long sum = 0;
  saturated = 0;

  for (int i = 0; i < NUM_SAMPLES; i++) {
    int raw = analogRead(STRETCH_PIN);

    if (raw == 0 || raw == 4095) {
      saturated++;
    }

    sum += raw;
    delay(2);
  }

  return sum / NUM_SAMPLES;
}

// Update statistics
void updateStats(Statistics &s,
                 int stretch,
                 int saturated) {
  s.count++;
  s.sum += stretch;
  s.squaredSum += (double)stretch * stretch;

  if (stretch < s.minValue) {
    s.minValue = stretch;
  }

  if (stretch > s.maxValue) {
    s.maxValue = stretch;
  }

  s.saturated += saturated;
}

// Calculate mean
double getMean(Statistics &s) {
  if (s.count == 0) {
    return 0;
  }

  return s.sum / s.count;
}

// Print statistical results
void printStats(Statistics &s) {
  if (s.count == 0) {
    Serial.println("No measurements");
    return;
  }

  double mean = getMean(s);

  double variance =
      s.squaredSum / s.count - mean * mean;

  double sd = sqrt(fmax(0.0, variance));

  Serial.print("Samples: ");
  Serial.println(s.count);

  Serial.print("Mean stretch: ");
  Serial.println(mean, 2);

  Serial.print("Standard deviation: ");
  Serial.println(sd, 2);

  Serial.print("Minimum stretch: ");
  Serial.println(s.minValue);

  Serial.print("Maximum stretch: ");
  Serial.println(s.maxValue);

  Serial.print("Saturated raw ADC samples: ");
  Serial.println(s.saturated);
}

// Print final results
void printFinalResults() {
  Serial.println();
  Serial.println("===== IT-04.1 FINAL RESULTS =====");

  for (int i = 0; i < NUM_PHASES; i++) {
    Serial.println();

    Serial.print("PHASE ");
    Serial.print(i + 1);

    Serial.print(" - VIBRATION ");
    Serial.println(i % 2 == 1 ? "ON" : "OFF");

    printStats(phaseStats[i]);
  }

  Serial.println();
  Serial.println("===== OVERALL RESULTS =====");

  Serial.println("VIBRATION OFF:");
  printStats(offStats);

  Serial.println();

  Serial.println("VIBRATION ON:");
  printStats(onStats);

  double offMean = getMean(offStats);
  double onMean = getMean(onStats);

  double difference = onMean - offMean;

  Serial.println();

  Serial.print("Mean difference (ADC): ");
  Serial.println(difference, 2);

  if (offMean != 0) {
    double percentage =
        100.0 * difference / offMean;

    Serial.print("Percentage change: ");
    Serial.print(percentage, 2);
    Serial.println("%");
  }

  // Compare initial and final OFF phases
  double initialMean = getMean(phaseStats[0]);
  double finalMean = getMean(phaseStats[NUM_PHASES - 1]);

  Serial.print("Initial OFF mean: ");
  Serial.println(initialMean, 2);

  Serial.print("Final OFF mean: ");
  Serial.println(finalMean, 2);

  Serial.print("Baseline drift (ADC): ");
  Serial.println(finalMean - initialMean, 2);

  Serial.println("===== TEST COMPLETED =====");
}

void setup() {
  Serial.begin(115200);

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);

  analogReadResolution(12);

  digitalWrite(VIBRATION_PIN, LOW);

  Serial.println("IT-04.1");
  Serial.println("Stretch Sensor Vibration Test");
  Serial.println("Keep the stretch sensor fixed!");

  delay(5000);

  Serial.println("TEST STARTED");

  testStart = millis();
}

void loop() {
  unsigned long sampleStart = millis();
  unsigned long elapsed = sampleStart - testStart;

  // Stop after 70 seconds
  if (elapsed >= TEST_DURATION) {
    digitalWrite(VIBRATION_PIN, LOW);

    printFinalResults();

    while (true) {
      delay(1000);
    }
  }

  // Change motor state every 10 seconds
  int phase = elapsed / PHASE_DURATION;

  bool vibrating = (phase % 2 == 1);

  digitalWrite(
      VIBRATION_PIN,
      vibrating ? HIGH : LOW
  );

  // Read stretch sensor
  int saturated = 0;

  int stretch = readStretchSensor(saturated);

  // Store phase statistics
  updateStats(
      phaseStats[phase],
      stretch,
      saturated
  );

  // Store overall statistics
  if (vibrating) {
    updateStats(onStats, stretch, saturated);
  }
  else {
    updateStats(offStats, stretch, saturated);
  }

  // Print measurements
  Serial.print("Time_ms:");
  Serial.print(elapsed);

  Serial.print("\tPhase:");
  Serial.print(phase + 1);

  Serial.print("\tStretch:");
  Serial.print(stretch);

  Serial.print("\tSaturated:");
  Serial.print(saturated);

  Serial.print("\tVibration:");
  Serial.println(vibrating ? "ON" : "OFF");

  // Maintain sampling interval
  unsigned long processingTime =
      millis() - sampleStart;

  if (processingTime < SAMPLE_INTERVAL) {
    delay(SAMPLE_INTERVAL - processingTime);
  }
}
