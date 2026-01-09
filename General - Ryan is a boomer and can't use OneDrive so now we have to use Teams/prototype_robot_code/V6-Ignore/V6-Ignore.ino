/*Changes Needed:
- More consistent turning off of black puck
- Better control of LPA (Linear Puck Accelerator)
- Fix code for case 3, 4 (FARG, SHORTY)
  - I think the error lies in needing to turn a set distance before finding the goal. Check dist, str.
*/

#include "AS5600.h"
#include "Wire.h"
#include <DFRobot_TFmini.h>
#include <SoftwareSerial.h>
#include <Servo.h>

AS5600 as5600;
SoftwareSerial mySerial(12,13);
DFRobot_TFmini TFmini;
Servo catchServo;
float distance1[360];
#define pwm_left 5
#define pwm_right 6
#define left_fwrd A2
#define left_back 4
#define right_fwrd 11
#define right_back 10
#define left_line A0
#define right_line A1
#define catchIR 7
#define IN1_Pin 2   // L298N IN1 → direction
#define IN2_Pin 3   // L298N IN2 → direction
#define ENA_Pin 5   // L298N ENA → PWM speed control (This is likely for the drive motors, not the shooter based on user feedback)

int driveState [6] = {0, 1, 2, 3, 4, 5};
int pucksFired = 0;
int puck_cap = 0;
int first_encoder = 0;
int last_lidar = 0;
int last_encoder = 0;
int i = 0;
int midpoint = 0;
int range = 200;
const int color = 33;//threshold, above means not white.
bool is_driving = true;
bool bad_data = false;
int trueStart = 0;
bool delayingFinalPuck = false;
unsigned long finalPuckStartTime = 0;


enum GoalRange { SHORTY, SHORTG, MEDIUM, FARY, FARG };
GoalRange target;

void rotate(bool ccw, float speed) {
  if (ccw) { // Counter-clockwise rotation (left wheel backward, right wheel stopped)
    digitalWrite(left_fwrd, 0); digitalWrite(left_back, 1); analogWrite(pwm_left, speed); // Left motor backward
    digitalWrite(right_fwrd, 1); digitalWrite(right_back, 0); analogWrite(pwm_right, 0); // Right motor stopped
  } else { // Clockwise rotation (left motor forward, right wheel stopped)
    digitalWrite(left_fwrd, 1); digitalWrite(left_back, 0); analogWrite(pwm_left, speed); // Left motor forward
    digitalWrite(right_fwrd, 0); digitalWrite(right_back, 1); analogWrite(pwm_right, 0); // Right motor stopped
  }
}

void stopMotors() {
  digitalWrite(left_fwrd, 0); digitalWrite(left_back, 0); analogWrite(pwm_left, 0);
  digitalWrite(right_fwrd, 0); digitalWrite(right_back, 0); analogWrite(pwm_right, 0);
}

bool sweepForGoal(bool ccw, int &startAngle, int &endAngle, int minDist, int maxDist, int strengthThreshold, float sweepSpeed) {
  int validCount = 0;
  int badDataCount = 0;
  const int validThreshold = 3;
  bool postDetected = false;
  as5600.resetCumulativePosition();
  unsigned long startTime = millis();
  while(millis()-startTime < 8000){
    rotate(ccw, sweepSpeed);
    int dist, str;
    if (TFmini.measure()) { // Successfully measured
      dist = TFmini.getDistance();
      str = TFmini.getStrength();
      delay(0);
      if (postDetected) {
        if (dist < minDist || dist > maxDist || str < strengthThreshold) { //Bad Reading
          validCount++;
          if (validCount == 1){endAngle = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());}
          if (validCount >= 3) {
            postDetected = false;
            validCount = 0;
            stopMotors();

            return true;
          }
        } else if (validCount > 0 && (dist >= minDist && dist <= maxDist && str >= strengthThreshold)) {//Previous data good, discard
          validCount = 0;
        }
      } else {//Not yet found post
        if(dist >= minDist && dist <= maxDist && str >= strengthThreshold) { //On post, count data
          validCount++;
          if (validCount == 1){startAngle = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());}
          if (validCount >= 3) {
            postDetected=true; 
            validCount=0;
          }
        } else if (validCount > 0 && (dist < minDist || dist > maxDist || str < strengthThreshold)) {//Previous data bad, discard
          validCount = 0;
        } 
      }
    }
    if (target == SHORTG){
      delay(0);
    }
    else{
    delay(15);
    }
  }
  stopMotors();
  return false;
}

void aimSequence() {
  switch (pucksFired) {
    case 0: target = MEDIUM; break;
    case 1: target = SHORTG; break;
    case 2: target = FARY; break;
    case 3: target = FARG; break;
    case 4: target = SHORTY; break;
    default: return;
    }
  int minDist, maxDist, strengthThreshold;
  float sweepSpeed;

  switch (target) {
    case SHORTY: minDist = 40; maxDist = 80; strengthThreshold = 5000; sweepSpeed = 70; break;
    case SHORTG: minDist = 15; maxDist = 150; strengthThreshold = 2000; sweepSpeed = 70; break;
    case MEDIUM: minDist = 90; maxDist = 170; strengthThreshold = 2000; sweepSpeed = 70; break;
    case FARY: minDist = 180; maxDist = 220; strengthThreshold = 2500; sweepSpeed = 70; break;
    case FARG: minDist = 150; maxDist = 185; strengthThreshold = 2000; sweepSpeed = 70; break;
  }

  int start = -1, end = -1;
  
  bool found = sweepForGoal(false, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);

  if (!found) {
    found = sweepForGoal(true, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);
  }

  if (!found) {
    return;
  }

  // Calculate midpoint
  int midpoint = (start + end) / 2;

  const int STOP_TOLERANCE_DEGREES = 1;
  const int MIN_RELIABLE_PWM = 60;

  while (true) {
    int current = (4096*as5600.getRevolutions()+as5600.getCumulativePosition());
    int diff = midpoint - current;

    if (abs(diff) <= STOP_TOLERANCE_DEGREES) {
      stopMotors();
      break;
    } else {
      if (diff < 0) { //rotate CCW
        rotate(true, MIN_RELIABLE_PWM);
      } else {
        rotate(false, MIN_RELIABLE_PWM);
      }
    }
  }
  stopMotors();
  delay(200);
  catchServo.write(115);
  delay(200);
  shootPuck();
  pucksFired++;

  if(target == FARY){
    rotate(true, 60);
    delay(900);
  }
  if(target == FARG){
    rotate(true, 60);
    delay(2000);
  }
}

void shootPuck() {
  Serial.println("Shooting");
  stopMotors();
  delay(1200);

  digitalWrite(IN1_Pin, LOW);
  digitalWrite(IN2_Pin, HIGH);
  delay(1200);

  digitalWrite(IN2_Pin, LOW);
  delay(2000);
}

void setup() {
  delay(3000);
  Serial.begin(57600);
  TFmini.begin(mySerial);
  catchServo.attach(9);
  Wire.begin();

  pinMode(pwm_left, OUTPUT);
  pinMode(pwm_right, OUTPUT);
  pinMode(left_fwrd, OUTPUT);
  pinMode(left_back, OUTPUT);
  pinMode(right_fwrd, OUTPUT);
  pinMode(right_back, OUTPUT);
  pinMode(left_line, INPUT);
  pinMode(right_line, INPUT);
  pinMode(catchIR, INPUT);
  pinMode(IN1_Pin, OUTPUT);
  pinMode(IN2_Pin, OUTPUT);
  pinMode(ENA_Pin, OUTPUT);

  //Black Puck Code
  catchServo.write(135);
  delay(500);
  driveState[0] = 1; driveState[1] = 0; driveState[2] = 100;
  driveState[3] = 1; driveState[4] = 0; driveState[5] = 100;
  digitalWrite(left_fwrd, driveState[0]);
  digitalWrite(left_back, driveState[1]);
  analogWrite(pwm_left, driveState[2]);
  digitalWrite(right_fwrd, driveState[3]);
  digitalWrite(right_back, driveState[4]);
  analogWrite(pwm_right, driveState[5]);
  delay(400);
  stopMotors();
  catchServo.write(40); // Close servo to catch puck
  delay(250); // Wait for servo to move
  aimSequence();
  catchServo.write(135);
  rotate(true, 80);
  delay(500);
}

void loop() {
  int leftIR = digitalRead(left_line);
  int rightIR = digitalRead(right_line);

  if (leftIR && rightIR) {//both color
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 80;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 70;
  } else if (leftIR) {//left
    driveState[0] = 0; driveState[1] = 1; driveState[2] = 80;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 70;
  } else if (rightIR) {//right
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 80;
    driveState[3] = 0; driveState[4] = 1; driveState[5] = 70;
  } else {//no color
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 80;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 70;
  }

  if (!digitalRead(catchIR)) {
    if (pucksFired == 4 && !delayingFinalPuck) {
      // We're seeing the 5th (last) puck — delay processing
      catchServo.write(40); // Close servo to catch puck
      delayingFinalPuck = true;
      finalPuckStartTime = millis();
    }

    if (pucksFired == 4 && delayingFinalPuck) {
      // Check if delay time has passed
      if (millis() - finalPuckStartTime > 2000) { // 3 seconds
        stopMotors();
        delay(250);
        delay(500); // Wait for servo to move
        aimSequence();
        catchServo.write(135);
        delay(200);
        delayingFinalPuck = false;
      }
    }

    if (pucksFired < 4) { // normal behavior for first 4 pucks
      stopMotors();
      delay(250);
      catchServo.write(40); // Close servo to catch puck
      delay(500); // Wait for servo to move
      aimSequence();
      catchServo.write(135);
      delay(200);
    }
  }


  digitalWrite(left_fwrd, driveState[0]);
  digitalWrite(left_back, driveState[1]);
  analogWrite(pwm_left, driveState[2]);
  digitalWrite(right_fwrd, driveState[3]);
  digitalWrite(right_back, driveState[4]);
  analogWrite(pwm_right, driveState[5]);
}