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
int press_sense_left = 2; //left pressure sensor pin
int press_sense_right = 3; //right pressure sensor pin
int is_driving = 1; //integer for driving in between puck approaches
int array_tracker = 0; //used for finding what index in the LiDAR array the midpoint value is hiding



void setup() {
  // put your setup code here, to run once:
  Serial.begin(57600);
  TFmini.begin(mySerial);
  as5600.begin(4);  //  set direction pin.
  as5600.setDirection(AS5600_CLOCK_WISE);
  
  pinMode(pwm_left, OUTPUT); //initializes pin 5 as output, etc..
  pinMode(pwm_right, OUTPUT);
  pinMode(left_fwrd, OUTPUT);
  pinMode(left_back, OUTPUT);
  pinMode(right_fwrd, OUTPUT);
  pinMode(right_back, OUTPUT);
  pinMode(left_line, INPUT);
  pinMode(right_line, INPUT);
  pinMode(press_sense_left, INPUT_PULLUP);
  pinMode(press_sense_right, INPUT_PULLUP);
}

void loop() {
  Serial.println("Test Start");
  int array_size = 0;
  int lidar_array_1[40] = {0};
  int encoder_array_1[40] = {0};
  for(int i = 0; i < 40; i++){
    TFmini.measure();
    as5600.resetPosition();
    int distance = TFmini.getDistance();
    int angle = as5600.getCumulativePosition();
    lidar_array_1[i] += distance;
    delay(100);
    encoder_array_1[i] += angle;
    delay(100);
  }
  for(int i = 0; i < 40; i++){
    Serial.println("Stored distance values:");
    Serial.println(lidar_array_1[i]);
  }
  for(int i = 0; i < 40; i++){
    Serial.println("Stored angle values:");
    Serial.println(encoder_array_1[i]);
    }  
  for(int i = 0; i < 40; i++){
    int check_array = lidar_array_1[i];
    if(check_array >= 0){
      array_size = array_size + 1;
    }
    
  }
  Serial.println("Array size:");
  Serial.println(array_size);
  int lidar_array_2[array_size] = {0};
  int encoder_array_2[array_size] = {0};
  int array_transfer_lidar = 0;
  int array_transfer_encoder = 0;
  for(int i = 0; i < 40; i++){
    array_transfer_lidar = lidar_array_1[i];
    array_transfer_encoder = encoder_array_1[i];
    if(array_transfer_lidar >= 0){
      lidar_array_2[i] = array_transfer_lidar;
      encoder_array_2[i] = array_transfer_encoder;
    }
  }
  for(int i = 0; i < array_size; i++){
    Serial.println("Stored distance values:");
    Serial.println(lidar_array_2[i]);
  }
  for(int i = 0; i < array_size; i++){
    Serial.println("Stored angle values:");
    Serial.println(encoder_array_2[i]);
  }
  int midpoint = ceil(array_size / 2);
  int shot_angle = encoder_array_2[midpoint];
  Serial.println("Midpoint in array:");
  Serial.println(midpoint);
  Serial.println("Shot angle:");
  Serial.println(shot_angle);
  
}

