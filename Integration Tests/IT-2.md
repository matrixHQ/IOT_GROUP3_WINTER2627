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
    while (true) {
      Serial.println("BNO055 not detected!");
      delay(1000);
    }
  }

  delay(1000);
  Serial.println("IT-02 Started");
}

void loop() {
  sensors_event_t event;
  bno.getEvent(&event);

  int stretch = analogRead(STRETCH_PIN);

  Serial.print("Time_ms:");
  Serial.print(millis());

  Serial.print("\tX:");
  Serial.print(event.orientation.x);

  Serial.print("\tY:");
  Serial.print(event.orientation.y);

  Serial.print("\tZ:");
  Serial.print(event.orientation.z);

  Serial.print("\tStretch:");
  Serial.println(stretch);

  delay(100);
}
