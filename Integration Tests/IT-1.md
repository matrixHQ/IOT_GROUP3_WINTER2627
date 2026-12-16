#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno(55, 0x29);

const int STRETCH_PIN = 34;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(100000);

  pinMode(STRETCH_PIN, INPUT);

  if (!bno.begin()) {
    Serial.println("BNO055 not detected!");
    while (true) {
      delay(1000);
    }
  }

  delay(1000);
  Serial.println("IT-01 Started");
}

void loop() {
  sensors_event_t event;
  bno.getEvent(&event);

  int stretch = analogRead(STRETCH_PIN);

  Serial.print("X:");
  Serial.print(event.orientation.x);

  Serial.print("\tY:");
  Serial.print(event.orientation.y);

  Serial.print("\tZ:");
  Serial.print(event.orientation.z);

  Serial.print("\tStretch:");
  Serial.println(stretch);

  delay(100);
}
