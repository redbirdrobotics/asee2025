const int IN1_Pin = 2;
const int IN2_Pin = 3;
const int ENA_Pin = 5;  // Must be a PWM-capable pin

void setup() {
  pinMode(IN1_Pin, OUTPUT);
  pinMode(IN2_Pin, OUTPUT);
  pinMode(ENA_Pin, OUTPUT);
}

void loop() {
  // — Forward at 100% —
  delay(1000);
  digitalWrite(IN1_Pin, HIGH);
  digitalWrite(IN2_Pin, LOW);
  analogWrite(ENA_Pin, 255);   // Full speed
  delay(1000);

  // — Stop briefly —
  analogWrite(ENA_Pin, 0);
  delay(2000);
}
