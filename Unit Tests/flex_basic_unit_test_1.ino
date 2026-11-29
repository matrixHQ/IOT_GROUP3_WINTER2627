void setup() {
    Serial.begin(115200);
    pinMode(34, INPUT);
}

void loop() {
    int value = analogRead(34);
    Serial.println(value);
    delay(100);
}
