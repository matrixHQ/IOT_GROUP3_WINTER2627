#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

Adafruit_BNO055 bno(55, 0x29);

const int I2C_SDA_PIN = 21;
const int I2C_SCL_PIN = 22;

imu::Quaternion qZero(1.0, 0.0, 0.0, 0.0);

bool isValidQuat(const imu::Quaternion& q) {
  double mag = sqrt(q.w()*q.w() + q.x()*q.x() + q.y()*q.y() + q.z()*q.z());
  return mag > 0.001;
}

void calibrateZero() {
  imu::Quaternion q = bno.getQuat();
  if (isValidQuat(q)) {
    q.normalize();
    qZero = q;
    Serial.println(">> Re-zeroed! Current orientation set as 0.0 deg.");
  }
}

float computeKneeFlexionDeg() {
  imu::Quaternion qCurr = bno.getQuat();
  if (!isValidQuat(qCurr)) return 0.0f;
  qCurr.normalize();

  imu::Quaternion qRel = qZero.conjugate() * qCurr;
  qRel.normalize();

  float w = constrain(abs((float)qRel.w()), 0.0f, 1.0f);
  return 2.0f * acos(w) * (180.0f / PI);
}

void setup() {
  Serial.begin(115200);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  if (!bno.begin(OPERATION_MODE_IMUPLUS)) {
    Serial.println("IMU NOT DETECTED! Check 3.3V, GND, SDA (21), SCL (22), and address 0x29.");
    while (1) {
      delay(1000);
    }
  }

  bno.setExtCrystalUse(true);

  Serial.println("Hold leg STRAIGHT (0 deg) for 1 second...");
  delay(1000);
  calibrateZero();
  Serial.println("Press 'R' on the ESP32 (or send 'z' in Serial Monitor) anytime to re-zero.");
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'z' || cmd == 'Z') {
      calibrateZero();
    }
  }

  float kneeFlexion = computeKneeFlexionDeg();

  Serial.print("Knee Flexion: ");
  Serial.print(kneeFlexion, 1);
  Serial.println(" deg");

  delay(50); // 20 Hz output
}
