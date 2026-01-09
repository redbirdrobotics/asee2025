#include "AS5600.h"
#include "Wire.h"
#include <DFRobot_TFmini.h>
#include <SoftwareSerial.h>

AS5600 as5600;
SoftwareSerial mySerial(12,13);
DFRobot_TFmini TFmini;

#define pwm_left 5
#define pwm_right 6
#define left_fwrd 4
#define left_back 9
#define right_fwrd 10
#define right_back 11
#define left_line A0
#define right_line A1
#define catchIR 3
int driveState [6] = {0, 0, 0, 0, 0, 0};
int pucksFired = 0;
//corresponds to lF, lB, lP, rF, rB, rP

const int color = 30; //The idea is that if the value is over this
//threshold, it is on black.

const int green = 1;
const int yellow = 2;
const int black = 3;
const int threshold = 4;

bool bad_data = false;
int first_encoder = 0;
int last_encoder = 0;
int last_lidar = 0;
int i = 0;


void setup() {
  Serial.begin(57600);
  TFmini.begin(mySerial);

  pinMode(pwm_left, OUTPUT);
  pinMode(pwm_right, OUTPUT);
  pinMode(left_fwrd, OUTPUT);
  pinMode(left_back, OUTPUT);
  pinMode(right_fwrd, OUTPUT);
  pinMode(right_back, OUTPUT);
  pinMode(left_line, INPUT);
  pinMode(right_line, INPUT);
  pinMode(catchIR, INPUT);
}

void loop() {
  //Determine if a puck is currently in catch, initiate shooting
  if (digitalRead(catchIR){
    shootingSequence();
  }

  //Determine if the robot sees lines
  int leftIR = analogRead(left_line);
  int rightIR = analogRead(right_line);
  if (leftIR > color && rightIR > color) {//noLine
      driveState[0] = 1;
      driveState[1] = 0;
      driveState[2] = 80;
      driveState[3] = 1;
      driveState[4] = 0;
      driveState[5] = 80;
  } else if (leftIR > color) { //turn left
      driveState[0] = 0;
      driveState[1] = 1;
      driveState[2] = 80;
      driveState[3] = 1;
      driveState[4] = 0;
      driveState[5] = 80;
  } else if (rightIR > color) { //turn right
      driveState[0] = 1;
      driveState[1] = 0;
      driveState[2] = 80;
      driveState[3] = 0;
      driveState[4] = 1;
      driveState[5] = 80;
  } else { //go forward
      driveState[0] = 1;
      driveState[1] = 0;
      driveState[2] = 80;
      driveState[3] = 1;
      driveState[4] = 0;
      driveState[5] = 80;
  }

  //set drive motors to proper state
  digitalWrite(left_fwrd, driveState[0]);
  digitalWrite(left_back, driveState[1]);
  analogWrite(pwm_left, driveState[2]);
  digitalWrite(right_fwrd, driveState[3]);
  digitalWrite(right_back, driveState[4]);
  analogWrite(pwm_right, driveState[5]);
}

//B GC YF GF YC
void shootingSequence (char color) {
  driveState[0] = 1;
  driveState[1] = 0;
  driveState[2] = 0;
  driveState[3] = 1;
  driveState[4] = 0;
  driveState[5] = 0;
  digitalWrite(left_fwrd, driveState[0]);
  digitalWrite(left_back, driveState[1]);
  analogWrite(pwm_left, driveState[2]);
  digitalWrite(right_fwrd, driveState[3]);
  digitalWrite(right_back, driveState[4]);
  analogWrite(pwm_right, driveState[5]);
  
  switch(pucksFired) {
    case 0: //Black
    
      pucksFired++;
      break;
    case 1: //Green Close
    
      pucksFired++;
      break;
    case 2: //Yellow Far
    
      pucksFired++;
      break;
    case 3: //Green Far
    
      pucksFired++;
      break;
    case 4: //Yellow Close
    
      pucksFired++;
      break;
  }

}

void aimSequence(bool farGoal) {

}
