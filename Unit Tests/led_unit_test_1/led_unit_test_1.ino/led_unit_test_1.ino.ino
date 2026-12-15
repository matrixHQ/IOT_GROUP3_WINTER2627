const int LED_PIN = 32;  // D32 (Row 10 on R side)

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.println("LED unit test");
}

void loop() {
  Serial.println("LED ON");
  digitalWrite(LED_PIN, HIGH);
  delay(1000);

  Serial.println("LED OFF");
  digitalWrite(LED_PIN, LOW);
  delay(1000);
}
