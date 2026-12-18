#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

Adafruit_BNO055 bno(55, 0x29);

const int SDA_PIN = 21;
const int SCL_PIN = 22;
const int STRETCH_PIN = 34;

unsigned long startTime;

void setup() {
    Serial.begin(115200);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);

    pinMode(STRETCH_PIN, INPUT);
    analogReadResolution(12);

    if (!bno.begin()) {
        while (true) {
            Serial.println("BNO055 not detected!");
            delay(1000);
        }
    }

    Serial.println("BNO055 detected successfully!");
    Serial.println("Keep both sensors stationary for 6 seconds.");

    delay(6000);

    Serial.println("===== SYSTEM READY =====");
    Serial.println("===== IT-02 STARTED =====");

    startTime = millis();
}

void loop() {
    sensors_event_t event;
    bno.getEvent(&event);

    int stretch = analogRead(STRETCH_PIN);

    Serial.print("Time_ms:");
    Serial.print(millis() - startTime);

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
