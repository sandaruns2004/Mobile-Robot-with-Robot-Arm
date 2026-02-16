#include <Wire.h>
#include <MPU6050_light.h>
#include "Adafruit_TCS34725.h"
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>


#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDR 0x3C
#define TX2 44
#define RX2 43

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// -------------------- Line Sensors --------------------
const int lineSensorPins[7] = {1,2,3,4,5,6,7};

String incoming = "";

// -------------------- Motors & PWM (ESP32) --------------------
const int motorAIN1 = 15;
const int motorAIN2 = 16;
const int motorPWMA  = 17;
const int motorBIN1 = 18;
const int motorBIN2 = 19;
const int motorPWMB  = 20;

const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int pwmFreq = 5000;
const int pwmResolution = 8;

// -------------------- MPU6050 --------------------
#define SDA_PIN 8
#define SCL_PIN 9
MPU6050 mpu(Wire);
float alpha = 0.95;
unsigned long lastMicros = 0;
float pitch=0, roll=0, yaw=0;
float targetYaw=0, yawTolerance=4.0;

// -------------------- Ultrasonic --------------------
#define TRIG1 10
#define ECHO1 46
#define TRIG2 11
#define ECHO2 12
#define TRIG3 13
#define ECHO3 14

long leftultra = 0;
long rightultra = 0;
long middleultra = 0;

int SpLeft = 135;
int SpRight = 135;

const int robotWidth = 21;    
const int wallDistance = 35;        
const int sideThreshold = 10;        
const int frontThreshold = 9;      
const int exitThreshold = 30;        

// -------------------- PID for line following --------------------
float Kp=20.0, Ki=0.001, Kd=13.0;
float integral=0, lastError=0, derivativePrev=0;
float weights[7]= {5,3,1,0,-1,-3,-5};
int sensorRaw[7];
bool digitalSensor[7];
int digitalSum = 0;

const int ADC_MAX = 4095;
const int MAP_BLACK = 255;
const int WHITE_MIN=250, BLACK_MAX=3000;
const float LINE_LOST_THRESHOLD_SUM = 0.001;
const int DIGITAL_BLACK_THRESHOLD = 600;
const int PWM_MAX = 200;
const int MIN_MOTOR_WHEN_MOVING=40;
bool dashedLineLost = false;
unsigned long dashedLostTime = 0;
const unsigned long DASH_GAP_MAX = 120;

// -------------------- Path Navigation State --------------------
enum PathState {
  FOLLOWING_LINE,
  IN_BRANCH,
  DEAD_END_DETECTED,
  BACKTRACKING,
  AT_U_TURN
};

PathState pathState = FOLLOWING_LINE;
unsigned long deadEndDetectTime = 0;
bool isLeftBranch = false;
int lineFoundCounter = 0;

// -------------------- Ramp Detection --------------------
bool onRamp = false;
unsigned long rampStartTime = 0;
float lastPitchAngle = 0;
const float RAMP_PITCH_THRESHOLD = 15.0;
const int RAMP_SPEED_BOOST = 50;
const int RAMP_DETECTION_TIME = 500;

// -------------------- Robot States --------------------
enum Robot_State {
  START,
  TASK_1_LINE_FOLLOW,
  HANDLE_JUNCTION,
  FOLLOW_LINE,
  WALL_FOLLOW,
  TASK_1_PICK_BOX,
  CIRCULAR_CHAMBER_NAVIGATION,
  TASK_1_FIND_DROPZONE,
  TASK_1_DROP_BOX,
  TASK_1_RETURN_TO_LINE,
  TURN_LEFT,
  TURN_RIGHT,
  U_TURN,
  STOPPED,
  TASK_2,
  TASK_3_MOVE_CENTER,
  TASK_3_TURN_RIGHT_90,
  TASK_3_TURN_INTO_BRANCH,
  TASK_3_SEARCH_BALL,
  TASK_3_PICK_BALL,
  TASK_3_U_TURN,
  TASK_3_RETURN_TO_PATH,
  TASK_3_TURN_OUT_OF_BRANCH,
  TASK_3_EXIT,
  TASK_4,
  TASK_5,
  END
};

Robot_State robostate = START;
unsigned long actionStartMillis = 0;

// Box memory
bool gotRed = false;
bool gotBlue = false;
int carryingBox = 0;

const int RED_COLOR = 1;
const int BLUE_COLOR = 2;
const int RED_ZONE = 1;
const int BLUE_ZONE = 2;

unsigned long dashStart = 0;
const unsigned long DASH_THRESHOLD = 150;

// -------------------- Motor base speed --------------------
int baseSpeedA=150, baseSpeedB=150;
int speedA=baseSpeedA, speedB=baseSpeedB;

// -------------------- Setup --------------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RX2, TX2);
  Serial.println("ESP1 ready");
  delay(2000);

  for (int i = 0; i < 7; i++) {
    pinMode(lineSensorPins[i], INPUT);
  }

  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);

  ledcAttachChannel(motorPWMA, pwmFreq, pwmResolution, pwmChannelA);
  ledcAttachChannel(motorPWMB, pwmFreq, pwmResolution, pwmChannelB);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);
  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  ledcWrite(pwmChannelA, 0);
  ledcWrite(pwmChannelB, 0);

  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(400000);
  while(mpu.begin()!=0) { Serial.println("MPU6050 not found!"); delay(1000); }
  Serial.println("MPU6050 ready");
  mpu.calcOffsets();
  mpu.update();
  pitch = mpu.getAccAngleX();
  roll = mpu.getAccAngleY();
  yaw = 0;
  lastMicros = micros();

  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("SSD1306 init failed!");
    while(true);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0,0);
  display.println("Xbotics");
  display.setTextSize(1);
  display.setCursor(0, 24);
  display.println("Fusion Force");
  display.display();
  delay(1500);
}


void loop() {
  unsigned long now = millis();

  getdistances();
  updateMPU();
  readSensors();
  mapDigitalSensors();

  // ===== BOX DETECTION & PICKUP =====
  if (middleultra <= 12) {
    motorsStop();
    Serial.println("BOX DETECTED!");
    Serial2.println("BOX1");
    delay(2000);
    return;
  }

  followLineStep();
}

// -------------------- MPU + angle computation --------------------
void updateMPU() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) / 1000000.0;
  if (dt <= 0) dt = 0.001;
  lastMicros = nowMicros;

  mpu.update();
  float accPitch = mpu.getAccAngleX();
  float accRoll  = mpu.getAccAngleY();
  float gyroPitchRate = mpu.getGyroX();
  float gyroRollRate  = mpu.getGyroY();
  float gyroYawRate   = mpu.getGyroZ();

  pitch = alpha * (pitch + gyroPitchRate * dt) + (1 - alpha) * accPitch;
  roll  = alpha * (roll  + gyroRollRate  * dt) + (1 - alpha) * accRoll;
  yaw   = yaw + gyroYawRate * dt;

  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
}

float normalizeAngle(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// -------------------- Motor Functions --------------------
void motorsForwardPWM(int pwmLeft,int pwmRight) {
  digitalWrite(motorAIN1, LOW); 
  digitalWrite(motorAIN2,HIGH);
  digitalWrite(motorBIN1, LOW); 
  digitalWrite(motorBIN2,HIGH);

  pwmLeft=constrain(pwmLeft,0,PWM_MAX);
  pwmRight=constrain(pwmRight,0,PWM_MAX);

  if(pwmLeft>0 && pwmLeft<MIN_MOTOR_WHEN_MOVING){
    pwmLeft=MIN_MOTOR_WHEN_MOVING;
  }
  if(pwmRight>0 && pwmRight<MIN_MOTOR_WHEN_MOVING){
    pwmRight=MIN_MOTOR_WHEN_MOVING;
  }
  
  ledcWrite(motorPWMA,pwmRight);
  ledcWrite(motorPWMB,pwmLeft);
}


void motorsBackwardPWM(int pwmLeft,int pwmRight) {
  digitalWrite(motorAIN1, HIGH); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1, HIGH); 
  digitalWrite(motorBIN2,LOW);

  pwmLeft=constrain(pwmLeft,0,PWM_MAX);
  pwmRight=constrain(pwmRight,0,PWM_MAX);

  if(pwmLeft>0 && pwmLeft<MIN_MOTOR_WHEN_MOVING){
    pwmLeft=MIN_MOTOR_WHEN_MOVING;
  }
  if(pwmRight>0 && pwmRight<MIN_MOTOR_WHEN_MOVING){
    pwmRight=MIN_MOTOR_WHEN_MOVING;
  }
  
  ledcWrite(motorPWMA,pwmRight);
  ledcWrite(motorPWMB,pwmLeft);
}


void motorsStop() {
  digitalWrite(motorAIN1,LOW); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1,LOW); 
  digitalWrite(motorBIN2,LOW);
  ledcWrite(pwmChannelA,0); 
  ledcWrite(pwmChannelB,0);
}


void motorsTurnLeftInPlace(int pwm) {
  digitalWrite(motorAIN1,LOW); 
  digitalWrite(motorAIN2,HIGH);
  digitalWrite(motorBIN1,HIGH); 
  digitalWrite(motorBIN2,LOW);
  ledcWrite(motorPWMA,pwm); 
  ledcWrite(motorPWMB,pwm);
}

void motorsTurnRightInPlace(int pwm) {
  digitalWrite(motorAIN1,HIGH); 
  digitalWrite(motorAIN2,LOW);
  digitalWrite(motorBIN1,LOW); 
  digitalWrite(motorBIN2,HIGH);
  ledcWrite(motorPWMA,pwm); 
  ledcWrite(motorPWMB,pwm);
}

void readSensors() {
  
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0,0);
  display.println("Sensors");

  display.setTextSize(1);

  int x = 0;
  int y = 20;

  for (int i = 0; i < 7; i++) {
    int v = analogRead(lineSensorPins[i]);
    sensorRaw[i] = v;

    display.setCursor(x, y);
    display.print("S");
    display.print(i + 1);
    display.print(":");
    display.print(v);

    if (x == 0) {
      x = 64;
    } else {
      x = 0;
      y += 12;
    }
  }

  display.display();
}


void mapDigitalSensors() {
  digitalSum = 0;
  for (int i = 0; i < 7; i++) {
    digitalSensor[i] = (sensorRaw[i] >= DIGITAL_BLACK_THRESHOLD);
    if (digitalSensor[i]) digitalSum++;
  }
}


float getLineError() {
  float sumMapped = 0;
  float sumWeighted = 0;

  for (int i = 0; i < 7; i++) {
    float mapped = constrain(sensorRaw[i], WHITE_MIN, BLACK_MAX);
    float norm = (mapped - WHITE_MIN) / float(BLACK_MAX - WHITE_MIN);
    norm = constrain(norm, 0.0, 1.0);
    float intensity = pow(norm, 3) * MAP_BLACK;
    sumMapped += intensity;
    sumWeighted += intensity * weights[i];
  }

  if (sumMapped < LINE_LOST_THRESHOLD_SUM) {
    return 999.0;
  }

  return sumWeighted / sumMapped;
}

void motorsTurnLeftSlow() {
    int left = 0;
    int right = MIN_MOTOR_WHEN_MOVING + 10;
    motorsForwardPWM(left, right);
}

void motorsTurnRightSlow() {
    int left = MIN_MOTOR_WHEN_MOVING + 10;
    int right = 0;
    motorsForwardPWM(left, right);
}

// ==================== Ramp Detection Logic ====================
void detectRamp() {
  float pitchChange = abs(pitch - lastPitchAngle);
  lastPitchAngle = pitch;

  if (abs(pitch) > RAMP_PITCH_THRESHOLD) {
    if (!onRamp) {
      onRamp = true;
      rampStartTime = millis();
      Serial.println("RAMP DETECTED!");
    }
  } else {
    if (onRamp && millis() - rampStartTime > RAMP_DETECTION_TIME) {
      onRamp = false;
    }
  }
}

// -------------------- Follow line (PID) --------------------
void followLineStep() {
  detectRamp();

  float error = getLineError();

  if (error == 999.0) {
    integral = 0;
    lastError = 0;
    derivativePrev = 0;

    motorsStop();
    delay(120);

    motorsBackwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(200);
    motorsStop();
    delay(80);

    motorsTurnLeftSlow();  
    delay(350);
    motorsStop();
    delay(30);
    if (getLineError() != 999.0) return;

    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(180);
    motorsStop();
    delay(30);

    motorsTurnRightSlow();
    delay(350);
    motorsStop();
    delay(30);
    if (getLineError() != 999.0) return;

    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(180);
    motorsStop();
    delay(30);

    motorsForwardPWM(MIN_MOTOR_WHEN_MOVING, MIN_MOTOR_WHEN_MOVING);
    delay(200);
    motorsStop();

    return;
  }

  if (!isfinite(error) || isnan(error)) {
    error = 0;
    integral = 0;
    lastError = 0;
    derivativePrev = 0;
  }

  integral += error;
  integral = constrain(integral, -20, 20);

  float derivativeRaw = error - lastError;
  float derivative = derivativePrev * 0.5 + derivativeRaw * 0.5;
  lastError = error;
  derivativePrev = derivative;

  float correction = Kp * error + Ki * integral + Kd * derivative;

  float L = speedA + correction;
  float R = speedB - correction;

  // ===== RAMP SPEED BOOST =====
  if (onRamp) {
    L += RAMP_SPEED_BOOST;
    R += RAMP_SPEED_BOOST;
  }

  if (L < 0) { R += -L; L = 0; }
  if (R < 0) { L += -R; R = 0; }

  if (L > 0) L = (L > MIN_MOTOR_WHEN_MOVING) ? L : MIN_MOTOR_WHEN_MOVING;
  if (R > 0) R = (R > MIN_MOTOR_WHEN_MOVING) ? R : MIN_MOTOR_WHEN_MOVING;

  int leftPWM  = constrain((int)L, 0, PWM_MAX);
  int rightPWM = constrain((int)R, 0, PWM_MAX);

  Serial.print("err "); Serial.print(error, 3);
  Serial.print(" int "); Serial.print(integral, 3);
  Serial.print(" d "); Serial.print(derivative, 3);
  Serial.print(" corr "); Serial.print(correction, 3);
  Serial.print(" pitch "); Serial.print(pitch, 1);
  Serial.print(" L "); Serial.print(leftPWM);
  Serial.print(" R "); Serial.println(rightPWM);
  
  motorsForwardPWM(leftPWM, rightPWM);
}

// -------------------- Utility Functions --------------------
void pickBall(){
  Serial.print("Picking Ball");
}

void storeRedBox(){
  Serial.print("storeRedBox");
}

void storeBlueBox(){
  Serial.print("storeBlueBox");
}

void dropBox(){
  Serial.print("dropBox");
}

void pickBox(){
  Serial.print("pickBox");
}

int detectBoxColor(){
  Serial.print("detectBoxColor");
  return 4;
}

int detectGroundColor(){
  Serial.print("detectGroundColor");
  return 4;
}

int colorAligned(){
  Serial.print("colorAligned");
  return 4;
}

long readUltrasonic(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  long distance = duration * 0.0343 / 2;

  if (duration == 0) return -1;

  return distance;
}

void getdistances(){
  leftultra = readUltrasonic(TRIG1, ECHO1);
  rightultra = readUltrasonic(TRIG3, ECHO3);
  middleultra = readUltrasonic(TRIG2, ECHO2);

  if (leftultra < 0) leftultra = 300;
  if (rightultra < 0) rightultra = 300;
  if (middleultra < 0) middleultra = 300;

  delay(200);
}

void centerBetweenWalls() {
  float error = leftultra - rightultra;
  float Kp = 2;
  int correction = Kp * error;

  int leftMotorSpeed  = SpLeft - correction;
  int rightMotorSpeed = SpRight + correction;

  leftMotorSpeed  = constrain(leftMotorSpeed, 60, 150);
  rightMotorSpeed = constrain(rightMotorSpeed, 60, 150);

  Serial.print("LeftUltra: "); Serial.print(leftultra);
  Serial.print("  CentralUltra: "); Serial.print(middleultra);
  Serial.print("  RightUltra: "); Serial.print(rightultra);
  Serial.print("  Error: "); Serial.print(error);
  Serial.print("  Correction: "); Serial.print(correction);
  Serial.print("  LeftSpeed: "); Serial.print(leftMotorSpeed);
  Serial.print("  RightSpeed: "); Serial.println(rightMotorSpeed);

  motorsForwardPWM(leftMotorSpeed, rightMotorSpeed);
}