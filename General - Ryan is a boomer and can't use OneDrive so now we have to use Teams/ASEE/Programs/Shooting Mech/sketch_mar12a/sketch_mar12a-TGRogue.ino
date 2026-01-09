#include <Servo.h>

Servo myServo;

const int servoPin = 9;

void setup() {
  Serial.begin(9600);
  myServo.attach(servoPin);
  myServo.write(90);
}

void loop() {
  delay(100);
}
