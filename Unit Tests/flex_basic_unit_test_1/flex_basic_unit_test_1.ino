const int MOTOR_PIN = 25;

void setup() {
  Serial.begin(115200);
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);

  Serial.println("Vibration motor unit test");
}

void loop() {
  Serial.println("Motor ON");
  digitalWrite(MOTOR_PIN, HIGH);
  delay(2000);

  Serial.println("Motor OFF");
  digitalWrite(MOTOR_PIN, LOW);
  delay(2000);
}
