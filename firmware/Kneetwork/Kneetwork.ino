// =====================================================================
// KNEETWORK - main program (Dec 27 2026)
//
// Real knee angle from TWO motion sensors, together with:
//   - fast beep + vibration when the knee bends too far, then the voice
//   - exercise sessions: guided start, repetitions, sets, pause reminder, summary
//   - voice clips (voice_clips.h), language and silent mode from the patient page
//   - live data, warnings and sessions in Firebase
//
// HOW THE SENSORS ARE PLACED (as in Misk's photos, Dec 27)
//   IMU 1 (address pin -> 3V3, 0x29) = THIGH: standing in the breadboard, breadboard flat on the
//         thigh, printed Y arrow pointing to the knee
//   IMU 2 (address pin -> GND, 0x28) = SHIN: flat on the front of the shin, white label up,
//         cable side towards the knee
//   Placed differently? Change the 4 lines under "SENSOR PLACEMENT" below.
//
// AT START-UP: hold the leg straight and still for 3 seconds. That position is 0 degrees.
//   To set 0 again: start a session, press EN, or type z + Enter in the Serial Monitor.
// =====================================================================

// =====================================================================
// >>> STRETCH SENSOR ON / OFF SWITCH <<<
//   true  = the stretch sensor is connected and used
//   false = the stretch sensor is ignored; it can be unplugged
// After changing this word, upload the code to the board again.
// patient.html has a switch with the same name: set both to the same word.
// =====================================================================
#define USE_STRETCH_SENSOR false

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include <driver/i2s_std.h>
#include <driver/gpio.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <math.h>
#include <atomic>

// Loads local git-ignored WIFI_SSID, WIFI_PASS, and DB_URL
#include "secrets.h"

// Voice recordings (made with the clip converter page). An "empty" version of this
// file is fine: the device then plays short tones instead of voice.
#include "voice_clips.h"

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
#define AMPLITUDE 3000          // kept LOW on purpose (new speaker, Dec 27)
#define VOICE_VOLUME 0.05f         // 0.0 - 1.0, loudness of the voice clips (kept LOW on purpose: do not go above 0.08)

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

// ---- NEW v2: sessions, reps, calibration, pause ----
#define DEFAULT_TARGET_REPS   10      // reps per set (patient page can change it)
#define DEFAULT_TARGET_SETS   3       // sets per session
#define DEFAULT_TARGET_ANGLE  30.0f   // used if calibration is skipped
// v2.2: stricter reps (before, a 1-degree wobble near the limits could count as a rep)
#define REP_END_ANGLE         10.0f   // a rep "ends" when the knee is back below this (near straight)
#define REP_MIN_SWING         10.0f   // a rep must bend at least this much past REP_END_ANGLE
#define REP_START_FRACTION    0.5f    // a rep "starts" when the knee passes 50% of the target
#define REP_COUNT_FRACTION    0.7f    // a rep COUNTS if the peak reached 70% of the target
#define REP_MIN_MS            800     // a rep must last at least this long (filters jitter)
#define GOOD_REP_FRACTION     0.9f    // a GOOD rep reached 90% of the target...
#define GOOD_REP_MIN_MS       1200    // ...took at least 1.2 s (controlled) and had no warning
#define GOOD_REP_SAY_EVERY    5       // say "good rep" every 5th good rep in a row (and after a corrected rep)
// v2.2: slower, stricter calibration
#define CALIB_STILL_MS        3000    // leg must be still this long to save a position (was 2 s)
#define CALIB_STILL_RANGE     3.0f    // "still" = angle stays within 3 degrees for the whole hold
#define CALIB_MIN_BEND        20.0f   // target position must be bent at least this much (was 15)
#define CALIB_CLIP_WAIT_MS    3500    // give the voice + the patient time before measuring (was 2.5 s)
#define CALIB_DEBUG_MS        500     // Serial: print calibration progress every 0.5 s
#define CALIB_TIMEOUT_MS      20000   // repeat the instruction if nothing happens
#define CALIB_MAX_TRIES       3       // after this many tries calibration fails
#define PAUSE_MOVE_DEG        5.0f    // moving more than this counts as activity
#define PAUSE_REMIND_MS       45000   // "are you still there?" after 45 s without movement
#define PAUSE_MAX_REMINDERS   3       // after 3 reminders the session ends by itself
#define TOO_FAR_VOICE_AFTER_MS 2000   // v2.2: fast beep at once; the voice only if still too far after 2 s
#define TOO_FAR_REPEAT_MS     5000    // repeat "too far" voice every 5 s while it lasts
#define NOT_READY_AFTER_MS    2000    // bad sensor readings this long -> "device not ready"

// ---- Two motion sensors ----
#define MAX_START_BEND        40.0f   // refuse to save "straight = 0" if the knee looks bent more than this
#define MIN_IN_PLANE          0.35f   // below this the leg is lying on its side: no angle possible
#define ZERO_HOLD_MS          3000    // start-up: hold straight and still this long
#define ZERO_STILL_DEG        3.0f    // "still" = both sensors moved less than this
#define ZERO_REMIND_MS        12000   // repeat "straighten your leg" this often
#define IMU_GLITCH_MS         300     // ignore bad readings shorter than this
#define IMU_BUS_RESTART_MS    3000    // sensors silent this long: restart the sensor wires' driver
#define IMU_STUCK_MS          2000    // sensor answers but sends only zeros this long: restart it
#define IMU_I2C_HZ            100000  // the normal speed, as in the version that ran well
#define IMU_TEST_ROUND_MS     15000   // "t" test: length of each of its 4 rounds
#define PRINT_EVERY_MS        500     // Serial Monitor: show the angle twice per second

// Distinct Audio Modes (US #3 & US #13)
#define AUDIO_OFF         0
#define AUDIO_READY_CHIME 1
#define AUDIO_WARN_ALARM  2
#define AUDIO_REMOTE_TEST 3

// Voice clip numbers (same order as the clip list in the guide, minus 1)
enum VoiceClipId {
  CLIP_READY = 0,        // 1  "Device ready"
  CLIP_NOT_READY,        // 2  "Device not ready, check the sleeve"
  CLIP_STRAIGHTEN,       // 3  "Straighten your leg and hold still"
  CLIP_BEND_TARGET,      // 4  "Now bend to your target angle and hold"
  CLIP_CALIB_DONE,       // 5  "Calibration done, let's begin"
  CLIP_TOO_FAR,          // 6  "Too far, ease back"
  CLIP_STRETCH,          // 7  "Careful, slow down"
  CLIP_GOOD_REP,         // 8  "Good rep"
  CLIP_SET_DONE,         // 9  "Set complete, great job"
  CLIP_PAUSE,            // 10 "Are you still there? Continue or end the session"
  CLIP_BATTERY,          // 11 "Battery low" (not used yet: no battery wiring)
  CLIP_SESSION_END,      // 12 "Session ended, well done"
  CLIP_TOTAL
};

// When a clip has no recording yet, play a short tone instead (US #13 distinct cues)
const int   FALLBACK_FREQ[CLIP_TOTAL] = { 880, 300, 600, 700, 990, 1200, 1100, 1500, 1320, 500, 400, 1046 };
const int   FALLBACK_MS[CLIP_TOTAL]   = { 300, 700, 400, 400, 500, 400,  400,  120,  600,  500, 500, 700 };
// Silent mode: vibration pulse length for each clip (ms)
const int   VIBE_MS[CLIP_TOTAL]       = { 300, 1000, 400, 400, 600, 0, 0, 120, 600, 800, 800, 900 };

// Session states (also sent to Firebase as text)
enum SessionState { S_IDLE = 0, S_CALIB_STRAIGHT, S_CALIB_BEND, S_RUNNING };
const char* SESSION_STATE_NAMES[] = { "idle", "calibrating_straight", "calibrating_bend", "running" };

// The two BNO055 motion sensors. Only loop() (one task) ever talks to them.
#define BNO_REG_GRAVITY   0x2E
#define BNO_REG_MODE      0x3D
#define BNO_REG_TRIGGER   0x3F
#define BNO_MODE_IMU      0x08   // gyro + accelerometer, no compass

enum ImuState { IMU_OK = 0, IMU_NO_ANSWER, IMU_RESTARTED, IMU_ZEROS };
struct Imu {
  uint8_t address;
  const char* name;
  ImuState state;            // result of the last read
  bool wasOk;                // it has worked since the program started
  bool sawSilence;           // this dropout: it did not answer
  bool sawRestart;           // this dropout: it had restarted, so its power was interrupted
  unsigned long zerosSince;  // answers, but sends only zeros since this time
};
// Only for the "t" test: true = read the sensors the careful, slow way (50000, checks the wires first,
// restarts the driver after 0.3 s). false = the normal way.
bool carefulReading = false;

Imu thighImu = { 0x29, "IMU 1 (thigh)", IMU_NO_ANSWER, false, false, false, 0 };   // address pin -> 3V3
Imu shinImu  = { 0x28, "IMU 2 (shin)",  IMU_NO_ANSWER, false, false, false, 0 };   // address pin -> GND

// Survives a crash restart (not a power-off or the EN button), so the straight leg isn't needed again
RTC_NOINIT_ATTR uint32_t savedZeroMark;
RTC_NOINIT_ATTR float savedZeroDeg;
#define SAVED_ZERO_MARK 0x4B4E4545UL

i2s_chan_handle_t tx_chan = NULL;

// One direction in space
struct Vec3 { float x, y, z; };

// SENSOR PLACEMENT, written in each sensor's own printed arrows (X, Y, Z):
//   HINGE = the line the knee turns around, FRONT = straight out of the front of the leg
const Vec3 THIGH_HINGE = { 0, 0, -1 };   // minus Z
const Vec3 THIGH_FRONT = { -1, 0, 0 };   // minus X (X points down into the breadboard)
const Vec3 SHIN_HINGE  = { 0, 1, 0 };    // Y
const Vec3 SHIN_FRONT  = { 0, 0, -1 };   // minus Z (label up = chip side down)

// Knee angle state
bool kneeZeroed = false;               // false until the straight leg was saved as 0
float kneeZeroDeg = 0;                 // what the sensors showed at the straight-leg moment
Vec3 holdThigh, holdShin;              // start-up: position at the beginning of the hold
unsigned long zeroHoldSince = 0, lastZeroRemind = 0;
unsigned long imuBadSince = 0, lastBusRestart = 0, lastPrint = 0;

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
bool previousAngleWarning = false;
bool previousStretchWarning = false;
bool systemReady = false;

std::atomic<int> audioMode(AUDIO_OFF);
std::atomic<unsigned long> audioErrors(0);

// Voice playback (Core 1 asks, audio task on Core 0 plays)
QueueHandle_t voiceQueue = NULL;
std::atomic<bool> voiceAbort(false);
std::atomic<bool> voicePlaying(false);
std::atomic<int>  patientLanguage(0);    // 0 = en, 1 = ar, 2 = he
std::atomic<bool> patientSilent(false);  // true = vibration only
unsigned long vibePulseUntil = 0;        // short vibration pulse (silent mode cues)

int16_t audioBuffer[BUFFER_SIZE * 2];

unsigned long previousSample = 0;
unsigned long sampleCount = 0;
unsigned long maxProcessingUs = 0;
unsigned long maxIntervalMs = 0;
unsigned long invalidSince = 0;
bool notReadyAnnounced = false;

// --------------------------------
// Session state (Core 1 only)
// --------------------------------
int   sessionState = S_IDLE;
unsigned long sessionStartMs = 0;
unsigned long stepStartMs = 0;      // calibration step start
unsigned long stillSinceMs = 0;     // calibration: leg still since
int   calibTries = 0;
float targetAngle = DEFAULT_TARGET_ANGLE;
int   targetReps = DEFAULT_TARGET_REPS;
int   targetSets = DEFAULT_TARGET_SETS;
int   reps = 0, goodReps = 0, setReps = 0, setsDone = 0;
int   tooFarCount = 0, stretchCount = 0;
bool  inRep = false, repHadWarning = false;
bool  waitForStraight = false;   // after calibration the knee is still bent: count only once it is straight again
float repPeak = 0, maxAngle = 0, bestSafeAngle = 0, peakSum = 0;
float activityAnchorAngle = 0;
unsigned long lastActivityMs = 0;
int   pauseReminders = 0;
unsigned long lastTooFarClipMs = 0;
unsigned long angleWarnSinceMs = 0;   // v2.2: when the current "too far" started
unsigned long repStartMs = 0;         // v2.2: when the current rep started
int   goodStreak = 0;                 // v2.2: good reps in a row
bool  lastRepGood = true;             // v2.2: was the previous rep good?
float calibMin = 0, calibMax = 0;     // v2.2: angle range during the calibration hold
unsigned long lastCalibDebugMs = 0;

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

// NEW v2: session progress (Core 1 -> Core 0)
struct SessionInfo {
  int   state;
  int   reps, goodReps, setReps, setsDone, targetReps, targetSets;
  float targetAngle;
  unsigned long elapsedS;
};
SessionInfo sharedSession = { S_IDLE, 0, 0, 0, 0, DEFAULT_TARGET_REPS, DEFAULT_TARGET_SETS, DEFAULT_TARGET_ANGLE, 0 };

// NEW v2: finished-session summary waiting to be posted (Core 1 -> Core 0)
bool   pendingSummary = false;
String summaryJson    = "";

// Rising-edge violation snapshot for /logs (Core 1 -> Core 0)
bool   pendingLogEvent = false;
float  logAngle        = 0.0f;
int    logStretch      = 0;
String logReason       = "NONE";
bool   logInSession    = false;

// Remote configuration from Dashboard (Core 0 -> Core 1)
float cfgAngleThreshold   = DEFAULT_ANGLE_THRESHOLD;
float cfgStretchThreshold = DEFAULT_STRETCH_THRESHOLD;
bool  cfgManualAlert      = false;

// NEW v2: session command from the patient page (Core 0 -> Core 1)
#define CMD_NONE  0
#define CMD_START 1
#define CMD_STOP  2
int pendingCommand = CMD_NONE;
int cmdTargetReps  = DEFAULT_TARGET_REPS;
int cmdTargetSets  = DEFAULT_TARGET_SETS;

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

// NEW v2: read a text value, e.g. "language":"ar"
String extractJsonString(const String& json, const char* key, const String& fallback) {
  String pattern = "\"" + String(key) + "\":";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  int start = idx + pattern.length();
  while (start < (int)json.length() && json[start] == ' ') start++;
  if (start >= (int)json.length() || json[start] != '"') return fallback;
  int end = json.indexOf('"', start + 1);
  if (end < 0) return fallback;
  return json.substring(start + 1, end);
}

// NEW v2: read a big whole number (the page uses the time in ms as command id)
long long extractJsonLong(const String& json, const char* key, long long fallback) {
  String pattern = "\"" + String(key) + "\":";
  int idx = json.indexOf(pattern);
  if (idx < 0) return fallback;
  int start = idx + pattern.length();
  while (start < (int)json.length() && json[start] == ' ') start++;
  if (start >= (int)json.length()) return fallback;
  char c = json[start];
  if (!isdigit(c) && c != '-') return fallback;
  return atoll(json.c_str() + start);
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
  if (!USE_STRETCH_SENSOR) return 0;   // switched off: never touch the pin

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

void playVoice(int clipId, bool urgent = false);
void resetStretchBaseline(int value);

// --------------------------------
// Knee angle from both motion sensors
//   Each sensor feels which way is DOWN. That gives the tilt of the thigh and the tilt of the shin.
//        knee angle = thigh tilt - shin tilt - (the same thing at the straight-leg moment)
//   Lifting the whole leg changes both tilts together, so the knee angle stays the same.
//   No compass and no "forward" direction is used, so nothing drifts, and the angle is right again
//   by itself after a sensor lost its connection for a moment.
// --------------------------------
float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 cross3(Vec3 a, Vec3 b) {
  return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}

// --- talking to the sensors ---
// Careful way only: both wires must be high (free) before we start. The normal way leaves this to the
// ESP32's own I2C driver, which frees a blocked wire by itself at the next reading.
bool busFree() {
  if (!carefulReading) return true;
  for (int i = 0; i < 20; i++) {
    if (gpio_get_level((gpio_num_t)SDA_PIN) == 1 && gpio_get_level((gpio_num_t)SCL_PIN) == 1) return true;
    delayMicroseconds(100);
  }
  return false;
}

bool readRegs(uint8_t address, uint8_t reg, uint8_t* data, size_t count) {
  if (!busFree()) return false;
  Wire.beginTransmission(address);
  Wire.write(reg);
  bool ok = Wire.endTransmission(false) == 0 && Wire.requestFrom(address, count, true) == count;
  if (ok) {
    for (size_t i = 0; i < count; i++) data[i] = Wire.read();
  } else {
    while (Wire.available()) Wire.read();
    delay(3);   // let the failed transfer finish completely before the next one
  }
  return ok;
}

bool writeReg(uint8_t address, uint8_t reg, uint8_t value) {
  if (!busFree()) return false;
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  bool ok = Wire.endTransmission() == 0;
  if (!ok) delay(3);
  return ok;
}

void startBus() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(carefulReading ? 50000 : IMU_I2C_HZ);
  Wire.setTimeOut(50);
}

// Fresh start of the I2C driver. Also frees a sensor that got stuck in the middle of a transfer.
void restartBus() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
  delayMicroseconds(20);
  for (int i = 0; i < 9 && gpio_get_level((gpio_num_t)SDA_PIN) == 0; i++) {
    digitalWrite(SCL_PIN, LOW);
    pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
    delayMicroseconds(20);
    pinMode(SCL_PIN, INPUT_PULLUP);
    delayMicroseconds(20);
  }
  startBus();
}

// Reads "down" from one sensor (length made 1). false = no usable data; imu.state says why.
// A sensor that lost its power comes back asleep, so it is switched on again here.
bool readDown(Imu& imu, Vec3& g) {
  uint8_t d[6];
  if (!readRegs(imu.address, BNO_REG_GRAVITY, d, 6)) {
    imu.state = IMU_NO_ANSWER;
    imu.sawSilence = true;
    imu.zerosSince = 0;
    return false;
  }
  g.x = (int16_t)(d[0] | (d[1] << 8)) / 100.0f;
  g.y = (int16_t)(d[2] | (d[3] << 8)) / 100.0f;
  g.z = (int16_t)(d[4] | (d[5] << 8)) / 100.0f;
  float n = sqrtf(dot3(g, g));
  if (n > 8.5f && n < 11.0f) {   // a working sensor always shows about 9.8
    g = { g.x / n, g.y / n, g.z / n };
    imu.state = IMU_OK;
    imu.wasOk = true;
    imu.zerosSince = 0;
    return true;
  }

  uint8_t mode = 0;
  if (!readRegs(imu.address, BNO_REG_MODE, &mode, 1)) {
    imu.state = IMU_NO_ANSWER;
    imu.sawSilence = true;
  } else if ((mode & 0x0F) != BNO_MODE_IMU) {
    imu.state = IMU_RESTARTED;
    if (imu.wasOk) imu.sawRestart = true;
    if ((mode & 0x0F) != 0) {                       // another mode: it must go through "config" first
      writeReg(imu.address, BNO_REG_MODE, 0x00);
      delay(25);
    }
    writeReg(imu.address, BNO_REG_MODE, BNO_MODE_IMU);
    imu.zerosSince = 0;
  } else {
    imu.state = IMU_ZEROS;                          // just woke up: data comes in a moment
    if (imu.zerosSince == 0) imu.zerosSince = millis();
    if (millis() - imu.zerosSince >= IMU_STUCK_MS) {
      imu.zerosSince = 0;
      imu.wasOk = false;                            // we restart it ourselves: not a power problem
      writeReg(imu.address, BNO_REG_TRIGGER, 0x20);
    }
  }
  return false;
}

// After a dropout: one line per sensor that says what kind of dropout it was
void reportDropout(Imu& imu, unsigned long lastedMs) {
  if (imu.sawRestart)
    Serial.printf("[BACK] %s had RESTARTED: its power was interrupted (3V3 or GND).\n", imu.name);
  else if (imu.sawSilence)
    Serial.printf("[BACK] %s did not answer for %.1f seconds.\n", imu.name, lastedMs / 1000.0f);
  imu.sawRestart = imu.sawSilence = false;
}

// Type t + Enter: compares the two ways of reading the sensors, on the same wires, for 1 minute.
// The rounds take turns (normal, careful, normal, careful), so a wire that gets better or worse
// with time does not favour one of them. No sound and no vibration during the test.
void compareReadingWays() {
  audioMode.store(AUDIO_OFF);
  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  sharedReady = false;
  sharedWarning = false;
  sharedReason = "CALIBRATING";
  xSemaphoreGive(dataMutex);

  Serial.println("===== SENSOR TEST: 1 minute, don't touch anything =====");
  int rounds[2] = { 0, 0 }, failed[2] = { 0, 0 };
  unsigned long longest[2] = { 0, 0 };
  Vec3 g;
  for (int round = 0; round < 4; round++) {
    int way = round % 2;                    // 0 = normal, 1 = careful
    carefulReading = way == 1;
    restartBus();                           // same fresh start for both ways
    delay(200);
    unsigned long begin = millis(), badSince = 0, lastRestart = 0;
    int roundFailed = 0, roundReads = 0;
    while (millis() - begin < IMU_TEST_ROUND_MS) {
      unsigned long now = millis();
      bool a = readDown(thighImu, g);
      bool b = readDown(shinImu, g);
      roundReads++;
      if (a && b) {
        badSince = 0;
      } else {
        roundFailed++;
        if (badSince == 0) badSince = now;
        unsigned long gap = now - badSince + 100;
        if (gap > longest[way]) longest[way] = gap;
        unsigned long wait = carefulReading ? IMU_GLITCH_MS : IMU_BUS_RESTART_MS;
        unsigned long again = carefulReading ? 1000 : IMU_BUS_RESTART_MS;
        if (now - badSince >= wait && (lastRestart == 0 || now - lastRestart >= again)) {
          lastRestart = now;
          restartBus();
        }
      }
      unsigned long used = millis() - now;
      if (used < 100) delay(100 - used);
    }
    rounds[way] += roundReads;
    failed[way] += roundFailed;
    Serial.printf("Round %d of 4 (%s): %d of %d readings failed\n",
                  round + 1, way ? "careful" : "normal", roundFailed, roundReads);
  }
  carefulReading = false;
  restartBus();
  for (int way = 0; way < 2; way++)
    Serial.printf("[TEST] %s way: %d of %d readings failed, longest gap %.1f seconds\n",
                  way ? "CAREFUL" : "NORMAL ", failed[way], rounds[way], longest[way] / 1000.0f);
  Serial.println("===== TEST FINISHED: send the two [TEST] lines =====");
  thighImu.sawSilence = shinImu.sawSilence = false;
  thighImu.sawRestart = shinImu.sawRestart = false;
  imuBadSince = 0;
}

// Angle between two directions, in degrees
float angleBetween(Vec3 a, Vec3 b) {
  Vec3 c = cross3(a, b);
  return atan2f(sqrtf(dot3(c, c)), dot3(a, b)) * 180.0f / PI;
}

// Brings any angle into -180..180
float wrap180(float d) {
  while (d > 180.0f)   d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// Tilt of one leg part around the knee's hinge line. false = the leg is lying on its side.
bool legTilt(Vec3 hinge, Vec3 front, Vec3 g, float& deg) {
  float along = dot3(g, hinge);
  if (1.0f - along * along < MIN_IN_PLANE * MIN_IN_PLANE) return false;
  deg = atan2f(dot3(hinge, cross3(front, g)), dot3(front, g)) * 180.0f / PI;
  return true;
}

// Knee bend before the "straight = 0" correction. Bending is positive.
bool rawKneeAngle(Vec3 thighG, Vec3 shinG, float& deg) {
  float thighTilt, shinTilt;
  if (!legTilt(THIGH_HINGE, THIGH_FRONT, thighG, thighTilt)) return false;
  if (!legTilt(SHIN_HINGE,  SHIN_FRONT,  shinG,  shinTilt))  return false;
  deg = wrap180(thighTilt - shinTilt);
  return true;
}

// Save the current position as "straight = 0".
// false = the knee is clearly bent, or a sensor is placed in another way than written above.
bool setKneeZero(Vec3 thighG, Vec3 shinG) {
  float raw;
  if (!rawKneeAngle(thighG, shinG, raw)) {
    Serial.println("[CHECK] The leg is lying on its side. Turn it so the knee cap points up or forward.");
    return false;
  }
  if (fabsf(raw) > MAX_START_BEND) {
    Serial.printf("[CHECK] The knee looks bent (about %.0f degrees). Straighten the leg. "
                  "Already straight? Then a sensor is turned another way than in the photos.\n", raw);
    return false;
  }
  kneeZeroDeg = raw;
  kneeZeroed = true;
  savedZeroDeg = raw;
  savedZeroMark = SAVED_ZERO_MARK;
  return true;
}

// Forget the 0 and wait for a straight, still leg
void askForZero() {
  kneeZeroed = false;
  savedZeroMark = 0;
  zeroHoldSince = 0;
  lastZeroRemind = 0;
}

// Runs every loop until the straight position is saved
void updateKneeZero(Vec3 thighG, Vec3 shinG, int rawStretch) {
  unsigned long now = millis();
  if (lastZeroRemind == 0 || now - lastZeroRemind >= ZERO_REMIND_MS) {
    lastZeroRemind = now;
    Serial.println("Hold the leg STRAIGHT and still for 3 seconds...");
    playVoice(CLIP_STRAIGHTEN);
  }
  if (zeroHoldSince == 0 || angleBetween(holdThigh, thighG) > ZERO_STILL_DEG || angleBetween(holdShin, shinG) > ZERO_STILL_DEG) {
    zeroHoldSince = now;
    holdThigh = thighG;
    holdShin = shinG;
    return;
  }
  if (now - zeroHoldSince < ZERO_HOLD_MS || voicePlaying.load()) return;
  zeroHoldSince = 0;
  if (!setKneeZero(thighG, shinG)) return;

  resetStretchBaseline(rawStretch);
  systemReady = true;
  digitalWrite(LED_PIN, HIGH);      // short blink + "device ready" (US #3, US #13)
  playVoice(CLIP_READY);
  delay(300);
  digitalWrite(LED_PIN, LOW);
  Serial.println("[PASS] Straight = 0 degrees. Ready.");
}

// --------------------------------
// NEW v2: Voice cues
// --------------------------------
// Ask for a voice clip. urgent = stop the clip that is playing and drop waiting ones.
// In silent mode nothing is played; a vibration pulse is given instead.
void playVoice(int clipId, bool urgent) {
  if (clipId < 0 || clipId >= CLIP_TOTAL) return;

  if (patientSilent.load()) {
    if (VIBE_MS[clipId] > 0) vibePulseUntil = millis() + VIBE_MS[clipId];
    return;
  }
  if (voiceQueue == NULL) return;

  if (urgent) {
    xQueueReset(voiceQueue);
    voiceAbort.store(true);
  } else if (clipId == CLIP_GOOD_REP && uxQueueMessagesWaiting(voiceQueue) > 0) {
    return; // "good rep" is not worth waiting for; skip it if the speaker is busy
  }
  xQueueSend(voiceQueue, &clipId, 0);
}

// Picks the recording for the patient's language; falls back to English.
const VoiceClipData* findClip(int clipId) {
  int lang = patientLanguage.load();
  if (lang < 0 || lang >= VOICE_LANGUAGES) lang = 0;
  if (VOICE_CLIPS[lang][clipId].length > 0) return &VOICE_CLIPS[lang][clipId];
  if (VOICE_CLIPS[0][clipId].length > 0) return &VOICE_CLIPS[0][clipId];
  return nullptr;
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
// Plays voice clips first; otherwise the tones (ready chime, warning alarm, remote test).
// --------------------------------
void audioTask(void* parameter) {
  float phase = 0;
  unsigned long modeStart = 0;
  int previousMode = AUDIO_OFF;

  // Current voice clip (or fallback tone)
  const VoiceClipData* clip = nullptr;
  float clipPos = 0;
  float clipStep = 1.0f;
  int   fallbackFreq = 0;
  unsigned long fallbackSamplesLeft = 0;

  while (true) {
    // Start the next voice clip if none is playing
    if (clip == nullptr && fallbackSamplesLeft == 0) {
      int nextId;
      if (xQueueReceive(voiceQueue, &nextId, 0) == pdTRUE) {
        voiceAbort.store(false);
        clip = findClip(nextId);
        if (clip != nullptr) {
          clipPos = 0;
          clipStep = (float)VOICE_SAMPLE_RATE / (float)SAMPLE_RATE;
        } else {
          fallbackFreq = FALLBACK_FREQ[nextId];
          fallbackSamplesLeft = (unsigned long)SAMPLE_RATE * FALLBACK_MS[nextId] / 1000;
        }
      }
    }
    if (voiceAbort.load()) {
      clip = nullptr;
      fallbackSamplesLeft = 0;
      voiceAbort.store(false);
    }
    voicePlaying.store(clip != nullptr || fallbackSamplesLeft > 0);

    int mode = audioMode.load();
    if (patientSilent.load()) mode = AUDIO_OFF;   // silent mode: no beeps either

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

      if (clip != nullptr) {
        // Voice clip: 8-bit samples, stretched to the I2S rate with linear interpolation
        uint32_t idx = (uint32_t)clipPos;
        if (idx + 1 < clip->length) {
          float frac = clipPos - idx;
          float a = clip->samples[idx];
          float b = clip->samples[idx + 1];
          sample = (int16_t)((a + (b - a) * frac) * 256.0f * VOICE_VOLUME);
          clipPos += clipStep;
        } else {
          clip = nullptr;   // finished
        }
      } else if (fallbackSamplesLeft > 0) {
        sample = AMPLITUDE * sin(phase);
        phase += 2.0f * PI * fallbackFreq / SAMPLE_RATE;
        fallbackSamplesLeft--;
      } else if (toneActive) {
        sample = AMPLITUDE * sin(phase);
        phase += 2.0f * PI * freqHz / SAMPLE_RATE;
      }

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
// Cloud sync timing (v2.1, Dec 27: faster uploads)
// --------------------------------
#define LIVE_PERIOD_MS     250    // aim: a new live upload about 4 times per second
#define SETTINGS_PERIOD_MS 1000   // one settings read per second (config and patient take turns)
#define SHOW_NET_TIMING    false  // true = Serial Monitor shows how long each upload takes

// Prints e.g. "[NET] live 180 ms (204)". A big number (1000+ ms) means a new secure connection was made.
void logNet(const char* what, unsigned long startMs, int code) {
  if (!SHOW_NET_TIMING) return;
  Serial.printf("[NET] %s %lu ms (%d)\n", what, millis() - startMs, code);
}

// --------------------------------
// Non-Blocking Firebase Sync Task (Core 0, Priority 1)
// v2.1: ONE secure connection is kept open and reused (before, every round opened a new one,
// which costs about 1-2 s on the ESP32). Live data is sent every round; only one settings
// read per round, so reads no longer hold back the live angle.
// --------------------------------
void firebaseSyncTask(void* parameter) {
  unsigned long lastSettingsPull = 0;
  bool readPatientNext = false;  // config and patient reads take turns
  long long lastCmdId = -1;      // -1 = not read yet (ignore old commands after a restart)

  WiFiClientSecure client;
  client.setInsecure();

  // Created ONCE, outside the loop. (If it is created inside the loop, it closes the
  // connection every time it is destroyed.)
  HTTPClient http;
  http.setReuse(true);
  http.setTimeout(3000);

  // "?print=silent" = Firebase answers without sending the data back (smaller, faster)
  const String liveUrl    = String(DB_URL) + "/live.json?print=silent";
  const String logUrl     = String(DB_URL) + "/logs.json?print=silent";
  const String sessUrl    = String(DB_URL) + "/sessions.json?print=silent";
  const String cfgUrl     = String(DB_URL) + "/config.json";
  const String patUrl     = String(DB_URL) + "/patient.json";

  while (true) {
    unsigned long roundStart = millis();

    if (WiFi.status() == WL_CONNECTED) {
      bool   readySnap;
      float  angleSnap;
      int    stretchSnap;
      float  diffSnap;
      bool   warnSnap;
      String reasonSnap;
      SessionInfo sessSnap;

      bool   doLog;
      float  lAngle;
      int    lStretch;
      String lReason;
      bool   lInSession;

      bool   doSummary;
      String summarySnap;

      xSemaphoreTake(dataMutex, portMAX_DELAY);
      readySnap   = sharedReady;
      angleSnap   = sharedAngle;
      stretchSnap = sharedStretch;
      diffSnap    = sharedStretchDiff;
      warnSnap    = sharedWarning;
      reasonSnap  = sharedReason;
      sessSnap    = sharedSession;

      doLog       = pendingLogEvent;
      lAngle      = logAngle;
      lStretch    = logStretch;
      lReason     = logReason;
      lInSession  = logInSession;
      pendingLogEvent = false;

      doSummary   = pendingSummary;
      summarySnap = summaryJson;
      pendingSummary = false;
      xSemaphoreGive(dataMutex);

      bool netError = false;
      unsigned long t0;
      int code;

      // A. PUT live telemetry to /live.json (US #1, US #3, US #5, US #7 session progress)
      String livePayload = "{\"ready\":" + String(readySnap ? "true" : "false") +
                           ",\"angle_deg\":" + String(angleSnap, 1) +
                           ",\"stretch_adc\":" + String(stretchSnap) +
                           ",\"stretch_diff\":" + String(diffSnap, 0) +
                           ",\"warning_active\":" + String(warnSnap ? "true" : "false") +
                           ",\"warning_reason\":\"" + reasonSnap + "\"" +
                           ",\"uptime_ms\":" + String(millis()) +
                           ",\"session\":{\"state\":\"" + String(SESSION_STATE_NAMES[sessSnap.state]) + "\"" +
                             ",\"reps\":" + String(sessSnap.reps) +
                             ",\"good_reps\":" + String(sessSnap.goodReps) +
                             ",\"set_reps\":" + String(sessSnap.setReps) +
                             ",\"sets_done\":" + String(sessSnap.setsDone) +
                             ",\"target_reps\":" + String(sessSnap.targetReps) +
                             ",\"target_sets\":" + String(sessSnap.targetSets) +
                             ",\"target_angle\":" + String(sessSnap.targetAngle, 1) +
                             ",\"elapsed_s\":" + String(sessSnap.elapsedS) + "}" +
                           "}";
      t0 = millis();
      code = -1;
      if (http.begin(client, liveUrl)) {
        http.addHeader("Content-Type", "application/json");
        code = http.PUT(livePayload);
        http.end();
      }
      logNet("live", t0, code);
      if (code < 0) netError = true;

      // B. POST server-timestamped violation record to /logs.json (US #6)
      if (doLog && !netError) {
        String logPayload = "{\"created_at\":{\".sv\":\"timestamp\"}"
                            ",\"angle_deg\":" + String(lAngle, 1) +
                            ",\"stretch_adc\":" + String(lStretch) +
                            ",\"reason\":\"" + lReason + "\"" +
                            ",\"in_session\":" + String(lInSession ? "true" : "false") + "}";
        t0 = millis();
        code = -1;
        if (http.begin(client, logUrl)) {
          http.addHeader("Content-Type", "application/json");
          code = http.POST(logPayload);
          http.end();
        }
        logNet("log", t0, code);
        if (code < 0) netError = true;
      }

      // B2. POST the finished session summary to /sessions.json (US #8, #9, #11)
      if (doSummary) {
        code = -1;
        if (!netError) {
          t0 = millis();
          if (http.begin(client, sessUrl)) {
            http.addHeader("Content-Type", "application/json");
            code = http.POST(summarySnap);
            http.end();
          }
          logNet("session summary", t0, code);
          if (code < 0) netError = true;
        }
        if (code < 200 || code >= 300) {
          // try again next round
          xSemaphoreTake(dataMutex, portMAX_DELAY);
          if (!pendingSummary) { pendingSummary = true; summaryJson = summarySnap; }
          xSemaphoreGive(dataMutex);
        }
      }

      // C. ONE settings read per round, at most once per SETTINGS_PERIOD_MS
      if (!netError && millis() - lastSettingsPull >= SETTINGS_PERIOD_MS) {
        lastSettingsPull = millis();
        readPatientNext = !readPatientNext;

        if (!readPatientNext) {
          // C1. Physiotherapist thresholds from /config.json (US #2)
          t0 = millis();
          code = -1;
          if (http.begin(client, cfgUrl)) {
            code = http.GET();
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
          logNet("read config", t0, code);
          if (code < 0) netError = true;
        } else {
          // C2. Patient settings + session commands from /patient.json
          t0 = millis();
          code = -1;
          if (http.begin(client, patUrl)) {
            code = http.GET();
            if (code == 200) {
              String body = http.getString();
              if (body != "null" && body.length() > 2) {
                String lang = extractJsonString(body, "language", "en");
                patientLanguage.store(lang == "ar" ? 1 : (lang == "he" ? 2 : 0));
                patientSilent.store(extractJsonBool(body, "silent", false));

                long long cmdId = extractJsonLong(body, "cmd_id", 0);
                if (lastCmdId < 0) {
                  lastCmdId = cmdId;           // first read after power-on: remember, don't act
                } else if (cmdId != lastCmdId) {
                  lastCmdId = cmdId;
                  String command = extractJsonString(body, "command", "");
                  xSemaphoreTake(dataMutex, portMAX_DELAY);
                  if (command == "start") {
                    pendingCommand = CMD_START;
                    cmdTargetReps = (int)extractJsonFloat(body, "target_reps", DEFAULT_TARGET_REPS);
                    cmdTargetSets = (int)extractJsonFloat(body, "target_sets", DEFAULT_TARGET_SETS);
                  } else if (command == "stop") {
                    pendingCommand = CMD_STOP;
                  }
                  xSemaphoreGive(dataMutex);
                }
              } else if (lastCmdId < 0) {
                lastCmdId = 0;
              }
            }
            http.end();
          }
          logNet("read patient", t0, code);
          if (code < 0) netError = true;
        }
      }

      // Connection broken (timeout, Wi-Fi hiccup): close it, the next round opens a fresh one
      if (netError) {
        client.stop();
        if (SHOW_NET_TIMING) Serial.println("[NET] connection lost, reconnecting next round");
      }
    }

    // Wait only for what is left of LIVE_PERIOD_MS (at least 20 ms, so other tasks can run)
    unsigned long used = millis() - roundStart;
    vTaskDelay(pdMS_TO_TICKS(used < LIVE_PERIOD_MS - 20 ? LIVE_PERIOD_MS - used : 20));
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
// NEW v2: re-measure the stretch baseline (straight, relaxed leg)
// --------------------------------
void resetStretchBaseline(int value) {
  baselineStretch = value;
  filteredStretch = value;
  for (int i = 0; i < SMOOTH_N; i++) smoothBuf[i] = value;
  smoothSum = (long)value * SMOOTH_N;
  smoothIdx = 0;
}

// --------------------------------
// NEW v2: sessions
// --------------------------------
void startSession(int repsPerSet, int sets) {
  targetReps = constrain(repsPerSet, 1, 50);
  targetSets = constrain(sets, 1, 10);
  reps = goodReps = setReps = setsDone = 0;
  tooFarCount = stretchCount = 0;
  inRep = repHadWarning = false;
  waitForStraight = false;
  goodStreak = 0;
  lastRepGood = true;
  repPeak = maxAngle = bestSafeAngle = peakSum = 0;
  calibTries = 0;
  pauseReminders = 0;

  // Guided calibration, step 1 (US #4)
  sessionState = S_CALIB_STRAIGHT;
  stepStartMs = millis();
  stillSinceMs = 0;
  playVoice(CLIP_STRAIGHTEN, true);
  Serial.println("[SESSION] Start -> calibration step 1 (straighten leg)");
}

// endedBy: "patient", "pause", "sets_done"
void endSession(const char* endedBy) {
  if (sessionState == S_IDLE) return;

  if (sessionState != S_RUNNING) {
    // stopped during calibration: nothing to save
    sessionState = S_IDLE;
    Serial.println("[SESSION] Cancelled during calibration");
    return;
  }

  unsigned long durationS = (millis() - sessionStartMs) / 1000;
  float avgPeak = reps > 0 ? peakSum / reps : 0;

  String s = "{\"ended_at\":{\".sv\":\"timestamp\"}";
  s += ",\"duration_s\":" + String(durationS);
  s += ",\"reps\":" + String(reps);
  s += ",\"good_reps\":" + String(goodReps);
  s += ",\"sets_done\":" + String(setsDone);
  s += ",\"target_reps\":" + String(targetReps);
  s += ",\"target_sets\":" + String(targetSets);
  s += ",\"target_angle\":" + String(targetAngle, 1);
  s += ",\"max_angle\":" + String(maxAngle, 1);
  s += ",\"best_safe_angle\":" + String(bestSafeAngle, 1);
  s += ",\"avg_peak_angle\":" + String(avgPeak, 1);
  s += ",\"too_far_count\":" + String(tooFarCount);
  s += ",\"stretch_count\":" + String(stretchCount);
  s += ",\"ended_by\":\"" + String(endedBy) + "\"}";

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  summaryJson = s;
  pendingSummary = true;
  xSemaphoreGive(dataMutex);

  sessionState = S_IDLE;
  playVoice(CLIP_SESSION_END, true);
  Serial.print("[SESSION] Ended (");
  Serial.print(endedBy);
  Serial.print("): ");
  Serial.println(s);
}

// Guided calibration steps. Runs every loop while calibrating. (US #4)
// angle here can be a little below 0, until the new "straight" is saved
void updateCalibration(Vec3 thighG, Vec3 shinG, float angle, int rawStretch) {
  unsigned long now = millis();

  // Let the instruction finish before measuring
  if (now - stepStartMs < CALIB_CLIP_WAIT_MS || voicePlaying.load()) {
    stillSinceMs = 0;
    return;
  }

  bool positionOk = (sessionState == S_CALIB_STRAIGHT) || (angle >= CALIB_MIN_BEND);

  // v2.2: "still" = the angle stays inside a 3-degree band for the whole hold
  // (before: only the change from one sample to the next was checked, so a slow drift looked "still")
  if (positionOk && stillSinceMs != 0 && angle >= calibMin - 0.001f && angle <= calibMax + 0.001f) {
    // still inside the band
  } else if (positionOk && stillSinceMs != 0 &&
             max(calibMax, angle) - min(calibMin, angle) <= CALIB_STILL_RANGE) {
    calibMin = min(calibMin, angle);
    calibMax = max(calibMax, angle);
  } else if (positionOk) {
    stillSinceMs = now;          // (re)start the hold from here
    calibMin = calibMax = angle;
  } else {
    stillSinceMs = 0;
  }

  // v2.2: show what calibration sees, so a wrong "moved on" can be explained
  if (now - lastCalibDebugMs >= CALIB_DEBUG_MS) {
    lastCalibDebugMs = now;
    Serial.printf("[CALIB] step %d | angle %.1f | need %s | holding %.1f s of %.1f | band %.1f-%.1f\n",
                  sessionState == S_CALIB_STRAIGHT ? 1 : 2, angle,
                  sessionState == S_CALIB_STRAIGHT ? "any still position" : ">= 20 deg + still",
                  stillSinceMs ? (now - stillSinceMs) / 1000.0f : 0.0f, CALIB_STILL_MS / 1000.0f,
                  calibMin, calibMax);
  }

  if (stillSinceMs != 0 && now - stillSinceMs >= CALIB_STILL_MS) {
    if (sessionState == S_CALIB_STRAIGHT) {
      // Save "straight" as 0 degrees and re-measure the stretch baseline
      if (!setKneeZero(thighG, shinG)) {   // knee clearly bent: keep waiting
        stillSinceMs = 0;
        return;
      }
      resetStretchBaseline(rawStretch);
      sessionState = S_CALIB_BEND;
      stepStartMs = now;
      stillSinceMs = 0;
      calibTries = 0;
      playVoice(CLIP_BEND_TARGET, true);
      Serial.printf("[CALIB] Straight saved (held %.1f-%.1f deg) -> step 2 (bend to target)\n", calibMin, calibMax);
    } else {
      // Save the target angle (keep it a bit under the physio's safe limit)
      float limit;
      xSemaphoreTake(dataMutex, portMAX_DELAY);
      limit = cfgAngleThreshold;
      xSemaphoreGive(dataMutex);
      targetAngle = min(angle, limit - ANGLE_HYSTERESIS);
      if (targetAngle < CALIB_MIN_BEND) targetAngle = CALIB_MIN_BEND;

      sessionState = S_RUNNING;
      waitForStraight = true;      // going back to straight now is not a rep
      sessionStartMs = now;
      lastActivityMs = now;
      activityAnchorAngle = angle;
      playVoice(CLIP_CALIB_DONE, true);
      Serial.print("[CALIB] Target angle saved: ");
      Serial.println(targetAngle, 1);
    }
    return;
  }

  // Nothing happened for a while: repeat the instruction, or give up
  if (now - stepStartMs > CALIB_TIMEOUT_MS) {
    calibTries++;
    if (calibTries >= CALIB_MAX_TRIES) {
      Serial.println("[CALIB] Failed (no stable position) -> session cancelled");
      sessionState = S_IDLE;
      playVoice(CLIP_NOT_READY, true);
      return;
    }
    stepStartMs = now;
    stillSinceMs = 0;
    playVoice(sessionState == S_CALIB_STRAIGHT ? CLIP_STRAIGHTEN : CLIP_BEND_TARGET, true);
  }
}

// Rep counting, sets, in-session voice warnings, pause detection. (US #1, #7, #8, #10, #13)
void updateRunningSession(float angle) {
  unsigned long now = millis();

  // The knee is still bent from "hold your target angle". Going back to straight is not a rep, and
  // nothing from it goes into the session's numbers. The beep, vibration and voice still warn.
  if (waitForStraight && angle <= REP_END_ANGLE) {
    waitForStraight = false;
    Serial.println("[REP] Leg is straight: counting starts now");
  }

  if (!waitForStraight && angle > maxAngle) maxAngle = angle;

  // --- in-session "too far" (v2.2) ---
  // The fast beep + vibration start AT ONCE (see the tone code in loop()).
  // The voice "too far, ease back" comes only if the knee is still too far after 2 s.
  if (angleWarning && !previousAngleWarning) {
    if (!waitForStraight) tooFarCount++;
    angleWarnSinceMs = now;
    lastTooFarClipMs = 0;
  }
  if (angleWarning && now - angleWarnSinceMs >= TOO_FAR_VOICE_AFTER_MS &&
      (lastTooFarClipMs == 0 || now - lastTooFarClipMs >= TOO_FAR_REPEAT_MS)) {
    playVoice(CLIP_TOO_FAR, true);
    lastTooFarClipMs = now;
  }
  if (stretchWarning && !previousStretchWarning) {
    if (!waitForStraight) stretchCount++;
    playVoice(CLIP_STRETCH, true);
  }

  // --- rep counting ---
  // v2.2: a rep = from near straight, bend past the start line, peak near the target,
  // back below REP_END_ANGLE, lasting at least REP_MIN_MS.
  float repStart = max(REP_END_ANGLE + REP_MIN_SWING, targetAngle * REP_START_FRACTION);
  float repCount = max(repStart, targetAngle * REP_COUNT_FRACTION);
  if (!inRep) {
    if (!waitForStraight && angle >= repStart) {
      inRep = true;
      repStartMs = now;
      repPeak = angle;
      repHadWarning = angleWarning || stretchWarning;
    }
  } else {
    if (angle > repPeak) repPeak = angle;
    if (angleWarning || stretchWarning) repHadWarning = true;

    if (angle <= REP_END_ANGLE) {
      inRep = false;
      unsigned long repMs = now - repStartMs;
      if (repPeak >= repCount && repMs >= REP_MIN_MS) {
        reps++;
        setReps++;
        peakSum += repPeak;
        bool good = !repHadWarning && repPeak >= targetAngle * GOOD_REP_FRACTION && repMs >= GOOD_REP_MIN_MS;
        bool sayGood = false;
        if (good) {
          goodReps++;
          goodStreak++;
          if (repPeak > bestSafeAngle) bestSafeAngle = repPeak;
          // Say it only when it means something: right after a corrected rep, or every 5th in a row
          sayGood = !lastRepGood || (goodStreak % GOOD_REP_SAY_EVERY == 0);
        } else {
          goodStreak = 0;
        }
        lastRepGood = good;
        Serial.printf("[REP] #%d peak %.1f (target %.1f) %.1f s -> %s%s\n", reps, repPeak, targetAngle, repMs / 1000.0f,
                      good ? "good" : (repHadWarning ? "had warning" : "not to target / too fast"),
                      sayGood ? " [say good rep]" : "");

        if (setReps >= targetReps) {
          setsDone++;
          setReps = 0;
          if (setsDone >= targetSets) {
            endSession("sets_done");
            return;
          }
          playVoice(CLIP_SET_DONE);
        } else if (sayGood) {
          playVoice(CLIP_GOOD_REP);
        }
      } else {
        Serial.printf("[REP] not counted: peak %.1f (needs %.1f), %.1f s (needs %.1f)\n",
                      repPeak, repCount, repMs / 1000.0f, REP_MIN_MS / 1000.0f);
      }
    }
  }

  // --- pause detection ---
  if (fabs(angle - activityAnchorAngle) > PAUSE_MOVE_DEG) {
    activityAnchorAngle = angle;
    lastActivityMs = now;
    pauseReminders = 0;
  } else if (now - lastActivityMs >= PAUSE_REMIND_MS) {
    lastActivityMs = now;
    pauseReminders++;
    if (pauseReminders > PAUSE_MAX_REMINDERS) {
      endSession("pause");
      return;
    }
    playVoice(CLIP_PAUSE);
  }
}

// --------------------------------
// System Initialization
// --------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("===== KNEETWORK START =====");

  pinMode(STRETCH_PIN, INPUT);
  pinMode(VIBRATION_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  analogReadResolution(12);
  startBus();

  // v2: audio starts first, so the device can SAY when something is wrong
  setupAudio();

  dataMutex = xSemaphoreCreateMutex();
  voiceQueue = xQueueCreate(4, sizeof(int));

  if (xTaskCreatePinnedToCore(audioTask, "AudioTask", 4096, NULL, 2, NULL, 0) != pdPASS) {
    Serial.println("[FAIL] Audio task creation");
    while (true) delay(1000);
  }

  // Look for both sensors for up to 4 seconds. If one is missing, the program goes on and keeps trying.
  Vec3 g;
  bool thighOk = false, shinOk = false;
  for (unsigned long t0 = millis(); millis() - t0 < 4000 && !(thighOk && shinOk); delay(50)) {
    if (!thighOk) thighOk = readDown(thighImu, g);
    if (!shinOk)  shinOk  = readDown(shinImu, g);
  }
  thighImu.sawSilence = shinImu.sawSilence = false;   // only later dropouts are reported
  Serial.println(thighOk ? "[PASS] IMU 1, thigh (0x29)" : "[FAIL] IMU 1, thigh (0x29) not found, still trying");
  Serial.println(shinOk  ? "[PASS] IMU 2, shin (0x28)"  : "[FAIL] IMU 2, shin (0x28) not found, still trying");
  if (!thighOk || !shinOk) {
    playVoice(CLIP_NOT_READY);              // US #3: "device not ready, check the sleeve"
    digitalWrite(VIBRATION_PIN, HIGH);
    delay(1000);
    digitalWrite(VIBRATION_PIN, LOW);
  }

  // Connect Wi-Fi before sensor baseline calibration so RF power settles first
  setupWiFi();

  if (xTaskCreatePinnedToCore(firebaseSyncTask, "FirebaseSync", 16384, NULL, 1, NULL, 0) != pdPASS) {
    Serial.println("[FAIL] Firebase sync task creation");
    while (true) delay(1000);
  }

  Serial.println(USE_STRETCH_SENSOR ? "Stretch sensor: ON" : "Stretch sensor: OFF");
  delay(1000);      // let the motion sensors settle

  esp_reset_reason_t why = esp_reset_reason();
  bool afterCrash = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
  if (afterCrash && savedZeroMark == SAVED_ZERO_MARK && fabsf(savedZeroDeg) <= MAX_START_BEND) {
    kneeZeroDeg = savedZeroDeg;
    kneeZeroed = true;
    systemReady = true;
    Serial.println("[BACK] The program restarted after a crash. The straight = 0 from before is still used.");
  } else {
    askForZero();   // loop() saves the straight leg as 0, then says "device ready"
  }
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

  // Read both motion sensors
  Vec3 thighG, shinG;
  bool thighOk = readDown(thighImu, thighG);
  bool shinOk  = readDown(shinImu, shinG);
  bool imusOk = thighOk && shinOk;

  if (imusOk) {
    if (imuBadSince != 0) {
      if (startMs - imuBadSince < IMU_GLITCH_MS)   // one missed reading is not worth a message
        thighImu.sawSilence = shinImu.sawSilence = false;
      reportDropout(thighImu, startMs - imuBadSince);
      reportDropout(shinImu, startMs - imuBadSince);
    }
    imuBadSince = 0;
  } else {
    if (imuBadSince == 0) imuBadSince = startMs;
    if (startMs - imuBadSince < IMU_GLITCH_MS) {   // one bad reading: skip it
      delay(50);
      return;
    }
    // Really gone: start the sensor wires' driver fresh. The saved 0 stays, because "down" is
    // the same after a restart.
    bool silent = thighImu.state == IMU_NO_ANSWER || shinImu.state == IMU_NO_ANSWER;
    if (silent && startMs - imuBadSince >= IMU_BUS_RESTART_MS && startMs - lastBusRestart >= IMU_BUS_RESTART_MS) {
      lastBusRestart = startMs;
      restartBus();
    }
  }

  // Serial Monitor: z + Enter = set 0 again, t + Enter = 1-minute sensor test
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'z' || c == 'Z') askForZero();
    if (c == 't' || c == 'T') {
      if (sessionState != S_IDLE) Serial.println("Stop the exercise session first, then type t");
      else { compareReadingWays(); previousSample = 0; return; }
    }
  }

  // The knee angle. kneeSigned can be a little below 0; "angle" (used everywhere else) never is.
  float raw = 0;
  bool onSide = imusOk && !rawKneeAngle(thighG, shinG, raw);
  float kneeSigned = wrap180(raw - kneeZeroDeg);
  float angle = max(0.0f, kneeSigned);

  int rawStretch = readStretch();

  // 0 or 4095 means the stretch sensor is disconnected (only matters if it is in use)
  bool stretchInvalid = USE_STRETCH_SENSOR && (rawStretch == 0 || rawStretch == 4095);

  if (!imusOk || !kneeZeroed || onSide || stretchInvalid) {
    // No movement warnings now, but keep the silent-mode pulse for "device not ready"
    digitalWrite(VIBRATION_PIN, (long)(vibePulseUntil - millis()) > 0 ? HIGH : LOW);
    digitalWrite(LED_PIN, LOW);
    audioMode.store(AUDIO_OFF);

    bool waitingForZero = imusOk && !kneeZeroed && !stretchInvalid;   // sensors fine, 0 not saved yet
    bool sensorsFine = imusOk && !stretchInvalid;                     // waiting for 0, or leg on its side

    // v2: if bad readings last, say "device not ready, check the sleeve" (once)
    if (sensorsFine) { invalidSince = 0; notReadyAnnounced = false; }
    else if (invalidSince == 0) invalidSince = millis();
    if (!sensorsFine && !notReadyAnnounced && millis() - invalidSince >= NOT_READY_AFTER_MS) {
      notReadyAnnounced = true;
      playVoice(CLIP_NOT_READY, true);
    }

    // Measurements must start again after a gap
    stillSinceMs = 0;
    stretchOverSince = 0;

    // Stop still works; Start is refused until the sensor is back
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    int badCommand = pendingCommand;
    pendingCommand = CMD_NONE;
    xSemaphoreGive(dataMutex);
    if (badCommand == CMD_STOP) endSession("patient");
    else if (badCommand == CMD_START) playVoice(waitingForZero ? CLIP_STRAIGHTEN : CLIP_NOT_READY, true);

    // Tell the cloud "not ready", so the last good angle does not look like a safe one.
    // warning = true because the physio dashboard only looks at the warning, not at "ready".
    xSemaphoreTake(dataMutex, portMAX_DELAY);
    sharedReady         = false;
    sharedWarning       = !sensorsFine;
    sharedReason        = waitingForZero ? "CALIBRATING" : (sensorsFine ? "LEG_ON_SIDE" : "SENSOR_ERROR");
    sharedSession.state = sessionState;
    xSemaphoreGive(dataMutex);

    if (waitingForZero) {
      updateKneeZero(thighG, shinG, rawStretch);
    } else if (millis() - lastPrint >= PRINT_EVERY_MS) {
      lastPrint = millis();
      if (!imusOk) Serial.printf("[FAIL] No data from%s%s\n", thighOk ? "" : " IMU 1 (thigh)", shinOk ? "" : " IMU 2 (shin)");
      else if (onSide) Serial.println("The leg is lying on its side: the knee angle can't be measured like this");
      else Serial.println("[FAIL] Invalid sensor reading (stretch)");
    }
    delay(100);
    return;
  }
  invalidSince = 0;
  notReadyAnnounced = false;

  // STRETCH FIX: smoothing (moving average of the last SMOOTH_N readings)
  smoothSum -= smoothBuf[smoothIdx];
  smoothBuf[smoothIdx] = rawStretch;
  smoothSum += rawStretch;
  smoothIdx = (smoothIdx + 1) % SMOOTH_N;
  filteredStretch = (float)smoothSum / SMOOTH_N;

  // Pull-up 10 kOhm to 3V3 + flex sensor to GND: stretching increases ADC reading
  float stretchDifference = filteredStretch - baselineStretch;

  // Read latest remote thresholds + session command
  float activeAngleThresh;
  float activeStretchThresh;
  bool  manualAlert;
  int   command;
  int   newReps, newSets;

  xSemaphoreTake(dataMutex, portMAX_DELAY);
  activeAngleThresh   = cfgAngleThreshold;
  activeStretchThresh = cfgStretchThreshold;
  manualAlert         = cfgManualAlert;
  command             = pendingCommand;
  newReps             = cmdTargetReps;
  newSets             = cmdTargetSets;
  pendingCommand      = CMD_NONE;
  xSemaphoreGive(dataMutex);

  // NEW v2: act on start / stop from the patient page
  if (command == CMD_START) {
    if (sessionState != S_IDLE) endSession("restarted");
    startSession(newReps, newSets);
  } else if (command == CMD_STOP) {
    endSession("patient");
  }

  float activeAngleRelease   = max(0.0f, activeAngleThresh - ANGLE_HYSTERESIS);
  float activeStretchRelease = max(0.0f, activeStretchThresh - STRETCH_HYSTERESIS);

  bool calibrating = (sessionState == S_CALIB_STRAIGHT || sessionState == S_CALIB_BEND);

  // IMU hysteresis (no angle warnings while calibrating: the zero is being re-set)
  if (calibrating)
    angleWarning = false;
  else if (angle >= activeAngleThresh)
    angleWarning = true;
  else if (angle <= activeAngleRelease)
    angleWarning = false;

  // STRETCH FIX: threshold + 300 ms duration + IMU angle agreement
  bool angleOk = !STRETCH_REQUIRE_ANGLE || (angle >= STRETCH_MIN_ANGLE);
  bool stretchCondition = USE_STRETCH_SENSOR && (stretchDifference >= activeStretchThresh) && angleOk && !calibrating;

  if (stretchCondition) {
    if (stretchOverSince == 0) stretchOverSince = millis();
    if (millis() - stretchOverSince >= STRETCH_HOLD_MS) stretchWarning = true;
  } else {
    stretchOverSince = 0;
  }

  // STRETCH FIX: release close to the threshold, or when the knee straightens
  if (calibrating || stretchDifference <= activeStretchRelease || (STRETCH_REQUIRE_ANGLE && angle < STRETCH_MIN_ANGLE - 5.0f))
    stretchWarning = false;

  // STRETCH FIX: auto re-zero when the knee is straight and still
  bool kneeStill = fabs(angle - previousAngle) < REZERO_MAX_MOVE;
  // v2: do not re-zero while the cord is clearly stretched, or it "eats" the stretch
  bool cordRelaxed = stretchDifference < activeStretchThresh * 0.5f;
  if (!calibrating && angle < REZERO_MAX_ANGLE && kneeStill && !stretchWarning && cordRelaxed) {
    baselineStretch += REZERO_RATE * (filteredStretch - baselineStretch);
  }

  // NEW v2: session logic
  if (calibrating) {
    updateCalibration(thighG, shinG, kneeSigned, rawStretch);
  } else if (sessionState == S_RUNNING) {
    updateRunningSession(angle);
  }
  bool inSession = (sessionState != S_IDLE);

  previousAngle = angle;
  previousAngleWarning = angleWarning;
  previousStretchWarning = stretchWarning;

  bool sensorWarning = angleWarning || stretchWarning;
  bool warning = sensorWarning || manualAlert;

  // Vibration: warnings + short pulses (silent-mode cues)
  bool vibe = warning || (long)(vibePulseUntil - millis()) > 0;
  digitalWrite(VIBRATION_PIN, vibe ? HIGH : LOW);
  digitalWrite(LED_PIN, warning ? HIGH : LOW);

  // Tones: outside a session keep the fast beep (daily-life alerts).
  // v2.2: "too far" (angle) beeps at once in a session too; the voice follows after 2 s.
  if (sensorWarning && (!inSession || angleWarning)) {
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

  sharedSession.state       = sessionState;
  sharedSession.reps        = reps;
  sharedSession.goodReps    = goodReps;
  sharedSession.setReps     = setReps;
  sharedSession.setsDone    = setsDone;
  sharedSession.targetReps  = targetReps;
  sharedSession.targetSets  = targetSets;
  sharedSession.targetAngle = targetAngle;
  sharedSession.elapsedS    = (sessionState == S_RUNNING) ? (millis() - sessionStartMs) / 1000 : 0;

  // Log sensor breaches on rising edge (US #6)
  if (sensorWarning && !previousWarning) {
    pendingLogEvent = true;
    logAngle        = angle;
    logStretch      = (int)round(filteredStretch);
    logReason       = reason;
    logInSession    = inSession;
  }
  xSemaphoreGive(dataMutex);

  previousWarning = sensorWarning;

  unsigned long processingUs = micros() - startUs;
  if (processingUs > maxProcessingUs)
    maxProcessingUs = processingUs;

  sampleCount++;

  // One short line, twice per second
  if (millis() - lastPrint >= PRINT_EVERY_MS) {
    lastPrint = millis();
    Serial.printf("Knee angle: %.0f degrees", angle);
    if (USE_STRETCH_SENSOR) Serial.printf(" | stretch %.0f", stretchDifference);
    if (warning) Serial.printf(" | WARNING: %s (limit %.0f)", reason.c_str(), activeAngleThresh);
    if (sessionState == S_RUNNING) Serial.printf(" | set %d, reps %d", setsDone + 1, setReps);
    Serial.println();
  }

  unsigned long elapsed = millis() - startMs;
  if (elapsed < 100)
    delay(100 - elapsed);
}
