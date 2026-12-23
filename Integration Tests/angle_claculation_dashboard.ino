// Kneetwork dual-IMU POC (ESP32 Arduino cores 2.x and 3.x)
// Based on the original single-IMU firmware; no stretch sensor.
// Start with local angle testing. Enable cloud only after local verification.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
// Select the I2S API provided by the installed ESP32 board package.
#if __has_include(<driver/i2s_std.h>)
  #include <driver/i2s_std.h>
  #define USE_NEW_I2S 1
#else
  #include <driver/i2s.h>
  #define USE_NEW_I2S 0
#endif
#include <math.h>

#define ENABLE_FIREBASE 0  // Set to 1 with your original secrets.h
#define ENABLE_AUDIO 1    // Set to 0 to isolate IMUs from I2S
#if ENABLE_FIREBASE
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "secrets.h"
#endif

#define SDA_PIN 21
#define SCL_PIN 22
#define VIBRATION_PIN 33
#define LED_PIN 32
#define I2S_BCLK 26
#define I2S_LRC 27
#define I2S_DIN 25
#define SAMPLE_RATE 32000
#define BUFFER_SIZE 256
#define AMPLITUDE 4000
#define DEFAULT_ANGLE_THRESHOLD 45.0f // Bench-test threshold, not clinical advice
#define ANGLE_HYSTERESIS 5.0f
#define SAMPLE_INTERVAL_MS 40 // 25 Hz target, as in the pilot study
#define AUDIO_OFF 0
#define AUDIO_READY_CHIME 1
#define AUDIO_WARN_ALARM 2
#define AUDIO_REMOTE_TEST 3

// Place 0x29 above knee (thigh); 0x28 below knee (shin).
Adafruit_BNO055 thigh(55, 0x29);
Adafruit_BNO055 shin(56, 0x28);

// Pure vector quaternion (w,x,y,z): use (0,1,0,0) for X or (0,0,0,1)
// for Z if your board is mounted with that axis along the thigh.
// Default assumes its Y axis is parallel to the thigh, not necessarily positive.
const imu::Quaternion THIGH_AXIS(0, 0, 1, 0);
imu::Quaternion neutralRelative;
imu::Quaternion shinAxis;
bool imusReady = false;
bool calibrated = false;
bool systemReady = false;
bool angleWarning = false, previousWarning = false;
unsigned long validSince = 0;
unsigned long lastSample = 0;
unsigned long sampleCount = 0;
unsigned long readyChimeStart = 0;
unsigned long audioErrors = 0;

int audioMode = AUDIO_OFF;
int previousAudioMode = AUDIO_OFF;
unsigned long audioModeStart = 0;
#if USE_NEW_I2S
i2s_chan_handle_t tx_chan = NULL;
#else
const i2s_port_t AUDIO_PORT = I2S_NUM_0;
#endif
bool audioReady = false, audioAttempted = false;
int16_t audioBuffer[BUFFER_SIZE * 2];
float audioPhase = 0;

SemaphoreHandle_t dataMutex;
bool sharedReady = false, sharedWarning = false;
float sharedAngle = 0;
String sharedReason = "CALIBRATING";
bool pendingLogEvent = false;
float logAngle = 0;
String logReason = "NONE";
float cfgAngleThreshold = DEFAULT_ANGLE_THRESHOLD;
bool cfgManualAlert = false;

// All IMU access remains on the Arduino loop; no extra I2C address checks.
bool normalizeQuat(imu::Quaternion &q) {
  double n = sqrt(q.w()*q.w()+q.x()*q.x()+q.y()*q.y()+q.z()*q.z());
  if (!isfinite(n) || n < 0.95 || n > 1.05) return false;
  q = imu::Quaternion(q.w()/n,q.x()/n,q.y()/n,q.z()/n);
  return true;
}
imu::Quaternion conjugateQ(const imu::Quaternion &q) {
  return imu::Quaternion(q.w(),-q.x(),-q.y(),-q.z());
}
imu::Quaternion multiplyQ(const imu::Quaternion &a, const imu::Quaternion &b) {
  return imu::Quaternion(
    a.w()*b.w()-a.x()*b.x()-a.y()*b.y()-a.z()*b.z(),
    a.w()*b.x()+a.x()*b.w()+a.y()*b.z()-a.z()*b.y(),
    a.w()*b.y()-a.x()*b.z()+a.y()*b.w()+a.z()*b.x(),
    a.w()*b.z()+a.x()*b.y()-a.y()*b.x()+a.z()*b.w());
}
imu::Quaternion rotateVector(const imu::Quaternion &q, const imu::Quaternion &v) {
  return multiplyQ(multiplyQ(q,v),conjugateQ(q));
}
double qdot(const imu::Quaternion &a,const imu::Quaternion &b) {
  return a.w()*b.w()+a.x()*b.x()+a.y()*b.y()+a.z()*b.z();
}
double clampUnit(double x) { return fmax(-1.0,fmin(1.0,x)); }

bool readRelative(imu::Quaternion &qT, imu::Quaternion &qS, imu::Quaternion &rel) {
  qT = thigh.getQuat();
  qS = shin.getQuat();
  if (!normalizeQuat(qT) || !normalizeQuat(qS)) return false;
  rel = multiplyQ(conjugateQ(qT),qS);
  return normalizeQuat(rel);
}

// Angle between the long axes of the thigh and shin, after straight-leg zeroing.
// Twist about the longitudinal axis does not change this metric. Lateral bending
// DOES contribute: assume sagittal-plane motion for a knee-flexion estimate.
float calculateAngle(const imu::Quaternion &rel) {
  imu::Quaternion shinInThigh = rotateVector(rel, shinAxis);
  double dot = THIGH_AXIS.x()*shinInThigh.x() +
               THIGH_AXIS.y()*shinInThigh.y() +
               THIGH_AXIS.z()*shinInThigh.z();
  return (float)(acos(clampUnit(dot))*180.0/PI);
}

void publishFault(const char *reason) {
  systemReady = false;
  angleWarning = previousWarning = false;
  validSince = 0;
  digitalWrite(VIBRATION_PIN, LOW);
  digitalWrite(LED_PIN, LOW);
  audioMode = AUDIO_OFF;
  xSemaphoreTake(dataMutex, portMAX_DELAY);
  sharedReady = false; sharedWarning = false; sharedReason = reason;
  xSemaphoreGive(dataMutex);
}

// Calibrate only on explicit request / startup, never automatically during motion.
// Valid quaternions must remain within 3 degrees of the first relative pose.
bool calibrateZero() {
  calibrated = false;
  publishFault("CALIBRATING");
  Serial.println("Straighten the test rig/leg to the reference zero; keep still for 3 seconds.");
  delay(3000);
  imu::Quaternion qT,qS,rel,first;
  double w=0,x=0,y=0,z=0;
  for (int i=0;i<30;i++) {
    if (!readRelative(qT,qS,rel)) { Serial.println("[FAIL] Invalid quaternion during zeroing"); return false; }
    if (i==0) first=rel;
    double d=qdot(first,rel);
    if (2*acos(clampUnit(fabs(d)))*180.0/PI > 3.0) {
      Serial.println("[FAIL] Movement during zeroing"); return false;
    }
    double sign=d<0?-1:1;
    w+=sign*rel.w(); x+=sign*rel.x(); y+=sign*rel.y(); z+=sign*rel.z();
    delay(40);
  }
  double n=sqrt(w*w+x*x+y*y+z*z);
  if (!isfinite(n)||n<1e-6) return false;
  neutralRelative=imu::Quaternion(w/n,x/n,y/n,z/n);
  // Map the calibrated thigh long axis into shin sensor coordinates.
  shinAxis=rotateVector(conjugateQ(neutralRelative),THIGH_AXIS);
  calibrated=true;
  Serial.println("[PASS] Relative zero calibrated; press c to recalibrate.");
  return true;
}

void printQuat(const imu::Quaternion &q) {
  Serial.print(q.w(),5); Serial.print(','); Serial.print(q.x(),5); Serial.print(',');
  Serial.print(q.y(),5); Serial.print(','); Serial.print(q.z(),5);
}

bool setupAudio() {
#if USE_NEW_I2S
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 4;
  chan_cfg.dma_frame_num = BUFFER_SIZE;
  chan_cfg.auto_clear = true;

  if (i2s_new_channel(&chan_cfg, &tx_chan, NULL) != ESP_OK) return false;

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

  if (i2s_channel_init_std_mode(tx_chan, &std_cfg) != ESP_OK ||
      i2s_channel_enable(tx_chan) != ESP_OK) {
    i2s_del_channel(tx_chan); tx_chan = NULL; return false;
  }

#else
  // ESP32 Arduino core 2.x / ESP-IDF 4.4 legacy driver.
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = 0;
  cfg.dma_buf_count = 4;
  cfg.dma_buf_len = BUFFER_SIZE;
  cfg.use_apll = false;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;
  if (i2s_driver_install(AUDIO_PORT, &cfg, 0, NULL) != ESP_OK) return false;

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = I2S_BCLK;
  pins.ws_io_num = I2S_LRC;
  pins.data_out_num = I2S_DIN;
  pins.data_in_num = I2S_PIN_NO_CHANGE;
  if (i2s_set_pin(AUDIO_PORT, &pins) != ESP_OK ||
      i2s_zero_dma_buffer(AUDIO_PORT) != ESP_OK) {
    i2s_driver_uninstall(AUDIO_PORT);
    return false;
  }
#endif
  Serial.println(USE_NEW_I2S ? "[PASS] Audio initialized (new I2S)" :
                               "[PASS] Audio initialized (legacy I2S)");
  return true;
}


#if ENABLE_FIREBASE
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


void firebaseSyncTask(void* parameter) {
  unsigned long lastConfigPull = 0;

  WiFiClientSecure client;
  client.setInsecure(); // Original prototype behavior; use verified TLS before production.

  while (true) {
    if (WiFi.status() == WL_CONNECTED) {
      bool   readySnap;
      float  angleSnap;
      bool   warnSnap;
      String reasonSnap;

      bool   doLog;
      float  lAngle;
      String lReason;

      xSemaphoreTake(dataMutex, portMAX_DELAY);
      readySnap   = sharedReady;
      angleSnap   = sharedAngle;
      warnSnap    = sharedWarning;
      reasonSnap  = sharedReason;

      doLog       = pendingLogEvent;
      lAngle      = logAngle;
      lReason     = logReason;
      pendingLogEvent = false;
      xSemaphoreGive(dataMutex);

      HTTPClient http;
      http.setTimeout(3000);

      // A. PUT live telemetry to /live.json (US #1, US #3, US #5)
      String liveUrl = String(DB_URL) + "/live.json";
      if (http.begin(client, liveUrl)) {
        http.addHeader("Content-Type", "application/json");
        String livePayload = "{\"ready\":" + String(readySnap ? "true" : "false") +
                             ",\"angle_deg\":" + (readySnap ? String(angleSnap, 1) : String("null")) +
                             ",\"stretch_available\":false,\"stretch_adc\":null,\"stretch_diff\":null" +
                             ",\"warning_active\":" + String(warnSnap ? "true" : "false") +
                             ",\"warning_reason\":\"" + reasonSnap + "\"" +
                             ",\"uptime_ms\":" + String(millis()) + "}";
        http.PUT(livePayload);
        http.end();
      }

      // B. POST server-timestamped violation record to /logs.json (US #6)
      if (doLog) {
        String logUrl = String(DB_URL) + "/logs.json";
        if (http.begin(client, logUrl)) {
          http.addHeader("Content-Type", "application/json");
          String logPayload = "{\"created_at\":{\".sv\":\"timestamp\"}"
                              ",\"angle_deg\":" + String(lAngle, 1) +
                              ",\"stretch_available\":false,\"stretch_adc\":null" +
                              ",\"reason\":\"" + lReason + "\"}";
          http.POST(logPayload);
          http.end();
        }
      }

      // C. GET remote angle settings from /config.json every ~1.2 s (US #2)
      if (millis() - lastConfigPull >= 1200) {
        lastConfigPull = millis();
        String cfgUrl = String(DB_URL) + "/config.json";
        if (http.begin(client, cfgUrl)) {
          int code = http.GET();
          if (code == 200) {
            String body = http.getString();
            if (body != "null" && body.length() > 2) {
              xSemaphoreTake(dataMutex, portMAX_DELAY);
              float candidate = extractJsonFloat(body, "angle_threshold", cfgAngleThreshold);
              if (isfinite(candidate) && candidate >= 0 && candidate <= 180) cfgAngleThreshold = candidate;
              cfgManualAlert      = extractJsonBool(body, "manual_alert", cfgManualAlert);
              xSemaphoreGive(dataMutex);
            }
          }
          http.end();
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(450)); // ~2 Hz cloud sync
  }
}

// --------------------------------
// Wi-Fi Initialization
// --------------------------------
void setupWiFi() {
  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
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


#endif

// Pause audio while calibration delays the sensor loop.
bool pauseAudio() {
#if USE_NEW_I2S
  return i2s_channel_disable(tx_chan) == ESP_OK;
#else
  return i2s_stop(AUDIO_PORT) == ESP_OK;
#endif
}

bool resumeAudio() {
#if USE_NEW_I2S
  return i2s_channel_enable(tx_chan) == ESP_OK;
#else
  if (i2s_start(AUDIO_PORT) != ESP_OK) return false;
  return i2s_zero_dma_buffer(AUDIO_PORT) == ESP_OK;
#endif
}

// Feed DMA from the same loop with a short timeout, no audio FreeRTOS task.
// Partial writes are resumed, timeout due to full DMA is not a fault.
void processAudio() {
  if (!audioReady) return;
  static size_t offset=sizeof(audioBuffer);
  unsigned long now=millis();
  if (audioMode!=previousAudioMode) {
    previousAudioMode=audioMode; audioModeStart=now;
    offset=sizeof(audioBuffer);
  }
  unsigned long t=now-audioModeStart;
  if (offset>=sizeof(audioBuffer)) {
    float freq=1000.0f; bool active=false;
    if (audioMode==AUDIO_READY_CHIME) {freq=880; active=t<120 || (t>=220 && t<340);}
    else if (audioMode==AUDIO_WARN_ALARM) {freq=1200; active=(t%300)<150;}
    else if (audioMode==AUDIO_REMOTE_TEST) {freq=660; active=(t%600)<400;}
    for (int i=0;i<BUFFER_SIZE;i++) {
      int16_t value=active ? (int16_t)(AMPLITUDE*sin(audioPhase)) : 0;
      audioBuffer[2*i]=audioBuffer[2*i+1]=value;
      audioPhase+=2.0f*PI*freq/SAMPLE_RATE;
      if(audioPhase>=2.0f*PI) audioPhase-=2.0f*PI;
    }
    offset=0;
  }
  size_t written=0;
#if USE_NEW_I2S
  esp_err_t result=i2s_channel_write(tx_chan, ((uint8_t*)audioBuffer)+offset,
                                    sizeof(audioBuffer)-offset,&written,1);
#else
  // Legacy timeout is measured in FreeRTOS ticks, not milliseconds.
  esp_err_t result=i2s_write(AUDIO_PORT, ((uint8_t*)audioBuffer)+offset,
                            sizeof(audioBuffer)-offset,&written,pdMS_TO_TICKS(1));
#endif
  offset+=written;
  if (result!=ESP_OK && result!=ESP_ERR_TIMEOUT) audioErrors++;
}

void setup() {
  Serial.begin(115200);
  pinMode(VIBRATION_PIN,OUTPUT); pinMode(LED_PIN,OUTPUT);
  digitalWrite(VIBRATION_PIN,LOW); digitalWrite(LED_PIN,LOW);
  Wire.begin(SDA_PIN,SCL_PIN); Wire.setClock(100000);
  delay(1000);
  bool t=thigh.begin(); bool s=shin.begin();
  Serial.print("IMU thigh (0x29): "); Serial.println(t?"OK":"FAILED");
  Serial.print("IMU shin (0x28): "); Serial.println(s?"OK":"FAILED");
  imusReady=t&&s;
  dataMutex=xSemaphoreCreateMutex();
  if(!dataMutex) { Serial.println("[FAIL] Mutex"); while(true) delay(1000); }
  delay(2000);
  if (imusReady) calibrateZero();
  else publishFault("IMU_NOT_INITIALIZED");
  // First verify local data before introducing I2S, as in the successful integration test.
  Serial.println("Time_ms,Thigh_QW,Thigh_QX,Thigh_QY,Thigh_QZ,Shin_QW,Shin_QX,Shin_QY,Shin_QZ,Knee_deg,RelativeRotation_deg,Threshold_deg,Status");
#if ENABLE_FIREBASE
  setupWiFi();
  if(xTaskCreatePinnedToCore(firebaseSyncTask,"FirebaseSync",16384,NULL,1,NULL,0)!=pdPASS)
    Serial.println("[FAIL] Firebase task; local operation continues");
#endif
}

void loop() {
  processAudio();
  if(Serial.available()) {
    char c=Serial.read();
    if((c=='c'||c=='C') && imusReady) {
      // Disable an active audio channel while calibration blocks the loop.
      if(audioReady && !pauseAudio()) { audioReady=false; Serial.println("[FAIL] Audio pause"); }
      calibrateZero();
      if(audioReady && !resumeAudio()) { audioReady=false; Serial.println("[FAIL] Audio restart"); }
    }
  }
  unsigned long now=millis();
  if(now-lastSample < SAMPLE_INTERVAL_MS) { delay(1); return; }
  lastSample=now;
  if(!imusReady || !calibrated) {
    publishFault(imusReady?"NOT_CALIBRATED":"IMU_NOT_INITIALIZED");
    delay(100); return;
  }
  imu::Quaternion qT,qS,rel;
  if(!readRelative(qT,qS,rel)) {
    publishFault("INVALID_IMU");
    calibrated=false; // Require a fresh zero after orientation loss.
    Serial.println("[FAIL] Invalid IMU data; straighten reference and send c to recalibrate.");
    return;
  }
  float angle=calculateAngle(rel);
  float relativeRotation=(float)(2*acos(clampUnit(fabs(qdot(neutralRelative,rel))))*180.0/PI);
  if(validSince==0) validSince=now;
  // Delay audio startup until 5 s of valid samples have been observed.
  if(ENABLE_AUDIO && !audioAttempted && now-validSince>=5000) {
    audioAttempted=true; audioReady=setupAudio();
    if(!audioReady) Serial.println("[FAIL] Audio; angle monitoring continues");
    // Re-check both sensors after changing the audio subsystem.
    if(!readRelative(qT,qS,rel)) {
      calibrated=false; publishFault("INVALID_AFTER_AUDIO");
      Serial.println("[FAIL] IMU lost after I2S init; send c after restoring zero."); return;
    }
    angle=calculateAngle(rel);
    relativeRotation=(float)(2*acos(clampUnit(fabs(qdot(neutralRelative,rel))))*180.0/PI);
  }
  float threshold; bool manualAlert;
  xSemaphoreTake(dataMutex,portMAX_DELAY);
  threshold=cfgAngleThreshold; manualAlert=cfgManualAlert;
  xSemaphoreGive(dataMutex);
  // Keep feedback OFF during the initial five-second IMU-only check.
  bool wasReady=systemReady;
  systemReady=now-validSince>=5000;
  if(systemReady && !wasReady) readyChimeStart=now;
  if(systemReady) {
    if(angle>=threshold) angleWarning=true;
    else if(angle<=fmaxf(0,threshold-ANGLE_HYSTERESIS)) angleWarning=false;
  } else angleWarning=false;
  bool warning=systemReady&&(angleWarning||manualAlert);
  digitalWrite(VIBRATION_PIN,warning?HIGH:LOW);
  digitalWrite(LED_PIN,warning?HIGH:LOW);
  audioMode=warning?(angleWarning?AUDIO_WARN_ALARM:AUDIO_REMOTE_TEST):
    (systemReady && now-readyChimeStart<340 ? AUDIO_READY_CHIME : AUDIO_OFF);
  String reason= !systemReady ? "BASELINE_CHECK" : angleWarning ? "ANGLE" : manualAlert ? "REMOTE_TEST" : "NONE";
  xSemaphoreTake(dataMutex,portMAX_DELAY);
  sharedReady=systemReady; sharedAngle=angle; sharedWarning=warning; sharedReason=reason;
  if(angleWarning&&!previousWarning) { pendingLogEvent=true; logAngle=angle; logReason="ANGLE"; }
  xSemaphoreGive(dataMutex);
  previousWarning=angleWarning;
  sampleCount++;
  Serial.print(now); Serial.print(','); printQuat(qT); Serial.print(','); printQuat(qS);
  Serial.print(','); Serial.print(angle,2); Serial.print(','); Serial.print(relativeRotation,2);
  Serial.print(','); Serial.print(threshold,1); Serial.print(','); Serial.println(reason);
}
