#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 imu1(55, 0x29);
Adafruit_BNO055 imu2(56, 0x28);

bool ready1;
bool ready2;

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
}

void printIMU(Adafruit_BNO055 &sensor) {
  imu::Vector<3> euler =
    sensor.getVector(Adafruit_BNO055::VECTOR_EULER);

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
  Serial.println(q.z(), 4);
}

void loop() {
  if (ready1) {
    Serial.print("IMU1 | ");
    printIMU(imu1);
  }

  if (ready2) {
    Serial.print("IMU2 | ");
    printIMU(imu2);
  }

  Serial.println("----------------");
  delay(500);
}
