#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno(55, 0x29);

void setup() {
  Serial.begin(115200);
  
  Wire.begin(21, 22);
  Wire.setClock(100000);

  delay(1000);

  if (!bno.begin()) {
    Serial.println("IMU NOT DETECTED!");
    while (1) {
      delay(1000);
    }
  }

  Serial.println("IMU connected successfully!");
  delay(1000);
}

void loop() {
  sensors_event_t event;
  bno.getEvent(&event);

  Serial.print("X: ");
  Serial.print(event.orientation.x);

  Serial.print(" | Y: ");
  Serial.print(event.orientation.y);

  Serial.print(" | Z: ");
  Serial.println(event.orientation.z);

  delay(200);
}