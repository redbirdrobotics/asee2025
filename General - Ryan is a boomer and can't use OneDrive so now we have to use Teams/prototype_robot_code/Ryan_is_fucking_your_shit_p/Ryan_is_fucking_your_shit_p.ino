/*Changes Needed:
  - CatchIR sensitivity needs changing
  - Shooting mechanism needs tweaking to work (use previous code shown in demo day?)
  - Catch Servo needs wiring and software attachment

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
uint16_t distance = 0;
uint16_t strength = 0;
#define pwm_left 5
#define pwm_right 6
#define left_fwrd 4
#define left_back 9
#define right_fwrd 10
#define right_back 11
#define left_line A0
#define right_line A1
#define catchIR 7
#define IN1_Pin 2   // L298N IN1 → direction
#define IN2_Pin 3   // L298N IN2 → direction
#define ENA_Pin 5   // L298N ENA → PWM speed control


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

enum GoalRange { SHORTY, SHORTG, MEDIUM, FARY, FARG };
GoalRange target;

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
    case SHORTY: minDist = 40; maxDist = 60; strengthThreshold = 10000; sweepSpeed = 70; break;
    case SHORTG: minDist = 45; maxDist = 75; strengthThreshold = 4000; sweepSpeed = 70; break;
    case MEDIUM: minDist = 110; maxDist = 130; strengthThreshold = 6000; sweepSpeed = 50; break;
    case FARY: minDist = 210; maxDist = 250; strengthThreshold = 1000; sweepSpeed = 30; break;
    case FARG: minDist = 195; maxDist = 215; strengthThreshold = 1600; sweepSpeed = 30; break;
  }

  int start = -1, end = -1;//Sweeps right
  bool found = sweepForGoal(true, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);

  if (!found) {
    found = sweepForGoal(false, start, end, minDist, maxDist, strengthThreshold, sweepSpeed);//sweeps left
  }

  if (!found) return;//gives up

}

//code to shoot puck goes here
 
}

//This code is two seperate shooting mechanisms, neither work. Ryan pls fix :o
/*
uint16_t distance = 0;
uint16_t strength = 0;
float distance1[360];
int array_tracker = 0; //used for finding what index in the LiDAR array the midpoint value is hiding

void stopMotors() {
  digitalWrite(left_fwrd, 0); digitalWrite(left_back, 0); analogWrite(pwm_left, 0);
  digitalWrite(right_fwrd, 0); digitalWrite(right_back, 0); analogWrite(pwm_right, 0);
}

void rotate(bool ccw, float speed) {
  if (ccw) {
    digitalWrite(left_fwrd, 0); digitalWrite(left_back, 1); analogWrite(pwm_left, speed);
    digitalWrite(right_fwrd, 1); digitalWrite(right_back, 0); analogWrite(pwm_right, speed);
  } else {
    digitalWrite(left_fwrd, 1); digitalWrite(left_back, 0); analogWrite(pwm_left, speed);
    digitalWrite(right_fwrd, 0); digitalWrite(right_back, 1); analogWrite(pwm_right, speed);
  }
}

bool sweepForGoal(bool ccw, int &startAngle, int &endAngle, int minDist, int maxDist, float sweepSpeed) {
  Serial.println("Test");
  const float loopDelay = 20.0;
  float degPerLoop = (sweepSpeed * loopDelay) / 1000.0;
  int validCount = 0;
  const int validThreshold = 3;
  bool postDetected = false;

  float startHeading = as5600.rawAngle() * 0.08789;
  float currentHeading = startHeading;
  float rotatedDegrees = 0;

//grabs current rotation when aiming
  while (rotatedDegrees < 180.0) { 
    float newHeading = as5600.rawAngle() * 0.08789;
    float delta = newHeading - currentHeading;

    if (ccw) {
      if (delta < -180) delta += 360;
      else if (delta > 180) delta -= 360;
    } else {
      if (delta > 180) delta -= 360;
      else if (delta < -180) delta += 360;
    }

    rotatedDegrees += fabs(delta);
    currentHeading = newHeading;

    int dist = TFmini.getDistance();

    if (dist > minDist && dist < maxDist) {
      validCount++;
      if (validCount >= validThreshold && !postDetected) {
        startAngle = (int)fmod(currentHeading + 360, 360);
        postDetected = true;
      }
    } else {
      if (postDetected && validCount >= validThreshold) {
        endAngle = (int)fmod(currentHeading + 360, 360);
        stopMotors();
        return true;
      }
      validCount = 0;
    }

    rotate(ccw, sweepSpeed == 30.0 ? 40 : 60);
    delay((int)loopDelay);
  }

  stopMotors();
  return false;
}

void aimSequence() {
  enum GoalRange { SHORT, MEDIUM, FAR };
  GoalRange target;

  switch (pucksFired) {
    case 0: target = MEDIUM; break;
    case 1: target = SHORT; break;
    case 2: target = FAR; break;
    case 3: target = FAR; break;
    case 4: target = SHORT; break;
    default: return;
  }
  int minDist, maxDist;
  float sweepSpeed;

  switch (target) {
    case SHORT: minDist = 100; maxDist = 400; sweepSpeed = 60.0; break;
    case MEDIUM: minDist = 401; maxDist = 800; sweepSpeed = 50.0; break;
    case FAR: minDist = 801; maxDist = 1500; sweepSpeed = 30.0; break;
  }
  int start = -1, end = -1;//Sweeps right
  bool found = sweepForGoal(true, start, end, minDist, maxDist, sweepSpeed);

  if (!found) {
    found = sweepForGoal(false, start, end, minDist, maxDist, sweepSpeed);//sweeps left
  }

  if (!found) return;//gives up

  int midpoint = (start + ((end - start + 360) % 360) / 2) % 360;
  while (true) {
    int current = (int)(as5600.rawAngle() * 0.08789);
    int diff = (midpoint - current + 360) % 360;
    if (diff < 3 || diff > 357) break;
    rotate(true, 60);
    delay(20);

    shootPuck();
  }

  Serial.println("EndAim");
  stopMotors();
  pucksFired++;
}

void shootPuck() {
  // — Forward at 100% —
  delay(1000);
  digitalWrite(IN1_Pin, HIGH);
  digitalWrite(IN2_Pin, LOW);
  analogWrite(ENA_Pin, 255);   // full duty cycle → full battery voltage to motor
  delay(1000);

  // — Stop briefly —
  analogWrite(ENA_Pin, 0);
  delay(2000);
}

int shooting_function(){
  int array_size = 0; //used to filter "good data" from "bad data" 
  int lidar_array_first[40] = {0};
  int encoder_array_first[40] = {0};
  int distance = TFmini.getDistance();
  int rotation = as5600.getCumulativePosition();
  digitalWrite(left_fwrd, HIGH);
  digitalWrite(left_back, LOW);
  digitalWrite(right_fwrd, LOW);
  digitalWrite(right_back, HIGH);
  analogWrite(pwm_left, 80);
  analogWrite(pwm_right, 90);
  for(int i = 0; i < 40; i++){
    lidar_array_first[i] += distance;
    delay(50);
    encoder_array_first[i] += rotation;
    delay(50);
    return lidar_array_first[40];
    return encoder_array_first[40];
    break;
  }
  analogWrite(pwm_left, 0);
  analogWrite(pwm_right, 0);
  for(int i = 0; i < 40; i++){
    int check = lidar_array_first[i];
    if (check != 0){
      array_size = array_size++;
    }
    return array_size;
    break;       
      }
  int lidar_array_fixed[array_size];
  int encoder_array_fixed[array_size];
  for(int i = 0; i < 40; i++){
    int transfer_lidar = lidar_array_first[i];
    int transfer_encoder = encoder_array_first[i];
    if(transfer_lidar != 0){
      lidar_array_fixed[array_tracker] = transfer_lidar;
      encoder_array_fixed[array_tracker] = transfer_encoder; 
      array_tracker = array_tracker++;    
    }
    return lidar_array_fixed[array_tracker];
    return encoder_array_fixed[array_tracker];
    return array_tracker;    
    break;
  }
  int midpoint = ceil(array_tracker / 2);
  int shot_angle = encoder_array_fixed[midpoint];
  int current_angle = as5600.getCumulativePosition();
  digitalWrite(left_fwrd, LOW);
  digitalWrite(left_back, HIGH);
  digitalWrite(right_fwrd, HIGH);
  digitalWrite(right_back, LOW);
  analogWrite(pwm_left, 80);
  analogWrite(pwm_right, 90);
  if (current_angle - shot_angle <= 10){
    analogWrite(pwm_left, 0);
    analogWrite(pwm_right, 0);
    //put code here to shoot the puck
    pucksFired++;
    array_tracker = 0;
    return pucksFired;
    return array_tracker;
  }
}
*/
void setup() {
  Serial.begin(57600);
  TFmini.begin(mySerial);
  catchServo.attach(1);//Change to correct pin
  Wire.begin();
  as5600.begin(4);  //  set direction pin.
  as5600.setDirection(AS5600_CLOCK_WISE);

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
}

void loop() {

  int leftIR = analogRead(left_line);
  int rightIR = analogRead(right_line);
  if (leftIR > color && rightIR > color) {//both color
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 70;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 95;
  } else if (leftIR > color) {//left
    driveState[0] = 0; driveState[1] = 1; driveState[2] = 60;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 60;
  } else if (rightIR > color) {//right
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 60;
    driveState[3] = 0; driveState[4] = 1; driveState[5] = 60;
  } else {//no color
    driveState[0] = 1; driveState[1] = 0; driveState[2] = 70;
    driveState[3] = 1; driveState[4] = 0; driveState[5] = 95;
  }
/*
  if (!digitalRead(catchIR)) { //collect puck, start firing 
    stopMotors();
    Serial.println("Puck detected");
    catchServo.write(0);
    delay(1000);
    shooting_function();
  }
*/
  digitalWrite(left_fwrd, driveState[0]);
  digitalWrite(left_back, driveState[1]);
  analogWrite(pwm_left, driveState[2]);
  digitalWrite(right_fwrd, driveState[3]);
  digitalWrite(right_back, driveState[4]);
  analogWrite(pwm_right, driveState[5]);

if(!digitalRead(catchIR)){
is_driving = false;
shooting_function();   
}
}


