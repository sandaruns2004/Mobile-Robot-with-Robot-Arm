#include <Wire.h>
#include <MPU6050_light.h>
#include "Adafruit_TCS34725.h"

// -------------------- Line Sensors --------------------
const int lineSensorPins[7] = {1, 2, 3, 4, 5, 6, 7}; // update if actual ADC pins differ

// -------------------- Motors & PWM (ESP32) --------------------
const int motorAIN1 = 15;
const int motorAIN2 = 16;
const int motorPWMA  = 17; // PWM pin for motor A (ENA)
const int motorBIN1 = 18;
const int motorBIN2 = 19;
const int motorPWMB  = 20; // PWM pin for motor B (ENB)

const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int pwmFreq = 5000;
const int pwmResolution = 8; // 0-255

// -------------------- MPU6050 --------------------
#define SDA_PIN 8
#define SCL_PIN 9
MPU6050 mpu(Wire);

// complementary filter
float alpha = 0.95;
unsigned long lastMicros = 0;

// angles
float pitch = 0;
float roll  = 0;
float yaw   = 0;

// ---------- Ultrasonic Pins (unused in this merge but defined) ----------
#define TRIG1 10
#define ECHO1 46

#define TRIG2 11
#define ECHO2 12

#define TRIG3 13
#define ECHO3 14

// -------------------- Speeds and tuning --------------------
int baseSpeedA = 150; // nominal PWM (0-255)
int baseSpeedB = 190;

int speedA = baseSpeedA;
int speedB = baseSpeedB;

// PID tuning (tuned starting values)
float Kp = 16.0;
float Ki = 0.001;
float Kd = 13.0;

// error storage for PID
float lastError = 0;
float integral = 0;
float derivativePrev = 0;

// sensor mapping weights
float weights[7] = {3.0, 2.0, 1.0, 0.0, -1.0, -2.0, -3.0};
int sensorRaw[7]; // last raw values
bool digitalSensor[7]; // thresholded sensors for junction detection

// -------------------- Line sensor reading & error calculation --------------------
const int ADC_MAX = 4095; // typical ESP32 ADC range - double-check for your board
const int MAP_BLACK = 255; // scale black to a big positive value
const int WHITE_MIN  = 250;
const int BLACK_MAX = 3000;

// lost-line detection
const float LINE_LOST_THRESHOLD_SUM = 1.0; // sum of mapped intensities under this -> line considered lost
unsigned long lostStartMillis = 0;
const unsigned long DASHED_MAX_MS = 200; // less than this treated as dashed

// digital threshold for black/white decision (tune to your sensors)
const int DIGITAL_BLACK_THRESHOLD = 1200; // raw ADC threshold above which sensor considered "black" (tune)

// current action state machine
enum RobotState { FOLLOW_LINE, TURN_LEFT, TURN_RIGHT, U_TURN, REVERSE_BACK, STOPPED, HANDLE_TJ, HANDLE_YJ };
RobotState robotState = FOLLOW_LINE;
unsigned long actionStartMillis = 0;

// yaw target for turn actions
float targetYaw = 0.0;
float yawTolerance = 4.0; // degrees tolerance when finishing a turn

// utility
const int PWM_MAX = 220;
const int MIN_MOTOR_WHEN_MOVING = 40; // ensure motors get minimal PWM to move

// timings for sensor printing etc (non-blocking)
unsigned long lastSensorPrint = 0;
unsigned long lastMPUPrint = 0;

// -------------------- Setup --------------------
void setup() {
  Serial.begin(115200);
  delay(2000);

  // sensors
  for (int i = 0; i < 7; i++) {
    pinMode(lineSensorPins[i], INPUT);
  }

  // motors direction pins
  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);

  // PWM setup for ESP32
  ledcAttachChannel(motorPWMA, pwmFreq, pwmResolution, pwmChannelA);
  ledcAttachChannel(motorPWMB, pwmFreq, pwmResolution, pwmChannelB);

  // Set pin modes for ultrasonics (if used later)
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  ledcWrite(pwmChannelA, 0);
  ledcWrite(pwmChannelB, 0);

  // MPU
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  byte status = mpu.begin();
  Serial.print("MPU6050 status: "); Serial.println(status);
  while (status != 0) {
    Serial.println("MPU6050 not connected!");
    delay(1000);
    status = mpu.begin();
  }
  Serial.println("MPU6050 connected.");
  mpu.calcOffsets();
  lastMicros = micros();

  // init angles to accelerometer reading first
  mpu.update();
  pitch = mpu.getAccAngleX();
  roll  = mpu.getAccAngleY();
  yaw   = 0;
}

// -------------------- Main loop (non-blocking) --------------------
void loop() {
  unsigned long now = millis();

  // update MPU at high frequency
  updateMPU();

  // periodic prints (for debugging)
  if (now - lastMPUPrint >= 150) {
    lastMPUPrint = now;
    Serial.print("Pitch: "); Serial.print(pitch, 2);
    Serial.print(" | Roll: "); Serial.print(roll, 2);
    Serial.print(" | Yaw: "); Serial.print(yaw, 2);
    Serial.println();
  }

  // read sensors at ~50ms
  static unsigned long lastSensorRead = 0;
  if (now - lastSensorRead >= 50) {
    lastSensorRead = now;
    readSensors();
    mapDigitalSensors(); // update digitalSensor[] for junction detection
  }

  // adjust speeds if on ramp (pitch)
  if (pitch > 10.0) {
    // climbing forward incline
    speedA = baseSpeedA + 40;
    speedB = baseSpeedB + 40;
  } else if (pitch < -10.0) {
    // going down - reduce or keep same but guard against runaway
    speedA = baseSpeedA;
    speedB = baseSpeedB;
  } else {
    speedA = baseSpeedA;
    speedB = baseSpeedB;
  }

  // default: follow line with PID
  follow_line();
}