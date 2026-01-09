#include "AS5600.h"
#include "Wire.h"

AS5600 as5600;   //  use default Wire

#include <DFRobot_TFmini.h>
#include <SoftwareSerial.h>

SoftwareSerial mySerial(12, 13); // RX, TX for LiDAR communication
float distance1[360];
DFRobot_TFmini  TFmini;
uint16_t distance = 0;
uint16_t strength = 0;

int pwm_left = 5; //left motor speed pin
int pwm_right = 6; //right motor speed pin
int left_fwrd = 9; //left motor forward pin
int left_back = 4; //left motor backwards pin
int right_fwrd = 10; //right motor forward pin
int right_back = 11; //right motor backwards pin
int left_line = 7; //left line following sensor pin
int right_line = 8; //right line following sensor pin
int puck_shot_count = 0; //counter used to track shots on goal, @2 starts black puck routine

bool is_driving = false; //integer for driving in between puck approaches
int start_button = 3;
bool bad_data = false;
int first_encoder = 0;
int last_encoder = 0;
int last_lidar = 0;
int i = 0;


int driving_function(){
  while (is_driving == true) {
    if (digitalRead(left_line) == LOW && digitalRead(right_line) == LOW) {
      digitalWrite(left_fwrd, HIGH);
      digitalWrite(right_fwrd, HIGH);
      digitalWrite(left_back, LOW);
      digitalWrite(right_back, LOW);
      analogWrite(pwm_left, 80);
      analogWrite(pwm_right, 80);
      delay(50);
        }
    if (digitalRead(left_line) == HIGH && digitalRead(right_line) == LOW) {
      digitalWrite(left_fwrd, LOW);
      digitalWrite(left_back, HIGH);
      digitalWrite(right_fwrd, HIGH);
      digitalWrite(right_back, LOW);
      analogWrite(pwm_left, 80);
      analogWrite(pwm_right, 80);
      delay(50);
        }
    if (digitalRead(left_line) == LOW && digitalRead(right_line) == HIGH){
      digitalWrite(left_fwrd, HIGH);
      digitalWrite(left_back, LOW);
      digitalWrite(right_fwrd, LOW);
      digitalWrite(right_back, HIGH);
      analogWrite(pwm_left, 80);
      analogWrite(pwm_right, 80);
      delay(50);
        }
    if (digitalRead(left_line) == HIGH && digitalRead(right_line) == HIGH){
      analogWrite(pwm_left, 0);
      analogWrite(pwm_right, 0);
      digitalWrite(left_fwrd, LOW);
      digitalWrite(left_back, HIGH);
      digitalWrite(right_fwrd, LOW);
      digitalWrite(right_back, HIGH);
      delay(50);
      analogWrite(pwm_left, 70);
      analogWrite(pwm_right, 70);
      delay(100);
      analogWrite(pwm_left, 0);
      analogWrite(pwm_right, 0);
      delay(50);
    }    
    
    }

  }

int shooting_function(){
  Serial.println("begin testing");
 while(is_driving == false) {
  Serial.println("2nd test");
  while(bad_data == false){
    delay(1000);
    TFmini.measure();
    Serial.println("3rd test");
    int measuredVal = TFmini.getDistance();
    Serial.println(measuredVal);
    as5600.getCumulativePosition();
    as5600.resetPosition();
    if(measuredVal > 2 && measuredVal < 1000) {
      delay(1000);
      first_encoder = as5600.getCumulativePosition();
      Serial.println("First encoder");
      Serial.println(first_encoder);
      do{
        TFmini.measure();
        last_lidar = TFmini.getDistance();
        delay(1000);
        Serial.println("Last Lidar");
        Serial.println(last_lidar);
        last_encoder = as5600.getCumulativePosition();
        Serial.println("Last encoder");
        Serial.println(last_encoder);
        while(last_lidar < 2 || last_lidar > 1000){
          delay(1000);
          
          i = i + 1;
          Serial.println("i count is");
          Serial.println(i);
          TFmini.measure();
          last_lidar = TFmini.getDistance();
          if(last_lidar > 2 && last_lidar < 1000) {
            i = 0;
            break;
          }
          else(i >= 10);
            break;
          
        }
      } while (i <= 10);
      bad_data = true;
    }
  }
  delay(1000);
  Serial.println("Last encoder");
  Serial.println(last_encoder);
  Serial.println("first encoder");
  Serial.println(first_encoder);
  float midpoint = ceil((last_encoder - first_encoder)/2);
  Serial.println("Midpoint is:");
  Serial.println(midpoint);
  last_encoder = 0;
  first_encoder = 0;
  i = 0;
}
}



void setup() {
  Serial.begin(57600);
  TFmini.begin(mySerial);
  
  pinMode(pwm_left, OUTPUT); //initializes pin 5 as output, etc..
  pinMode(pwm_right, OUTPUT);
  pinMode(left_fwrd, OUTPUT);
  pinMode(left_back, OUTPUT);
  pinMode(right_fwrd, OUTPUT);
  pinMode(right_back, OUTPUT);
  pinMode(left_line, INPUT);
  pinMode(right_line, INPUT);

  // put your setup code here, to run once:
}

void loop() {
driving_function();
shooting_function();


  }


  // put your main code here, to run repeatedly:


