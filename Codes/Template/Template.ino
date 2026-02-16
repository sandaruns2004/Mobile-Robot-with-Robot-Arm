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

// ---------- Ultrasonic Pins ----------
#define TRIG1 10
#define ECHO1 46

#define TRIG2 11
#define ECHO2 12

#define TRIG3 13
#define ECHO3 14

// -------------------- Speeds and tuning --------------------
int baseSpeedA = 190; // nominal PWM (0-255)
int baseSpeedB = 190;

int speedA = baseSpeedA;
int speedB = baseSpeedB;

// PID tuning (tune these)
float Kp = 10.0;
float Ki = 0.02;
float Kd = 8.0;

// error storage for PID
float lastError = 0;
float integral = 0;
float derivativePrev = 0;

// sensor mapping weights
float weights[7] = {3.0, 2.0, 1.0, 0.0, -1.0, -2.0, -3.0};
int sensorRaw[7]; // last raw values

// -------------------- Line sensor reading & error calculation --------------------
const int ADC_MAX = 4095; // typical ESP32 ADC range - double-check for your board
const int MAP_BLACK = 255; // scale black to a big positive value
const int WHITE_MIN  = 250;
const int BLACK_MAX = 3000;

// lost-line detection
const int LINE_LOST_THRESHOLD_SUM = 0.01; // sum of weighted mapped values under this -> line considered lost
unsigned long lostStartMillis = 0;
const unsigned long DASHED_MAX_MS = 200; // less than this treated as dashed

// current action state machine
enum RobotState { FOLLOW_LINE, TURN_LEFT, TURN_RIGHT, U_TURN, REVERSE_BACK, STOPPED, HANDLE_TJ, HANDLE_YJ };
RobotState robotState = FOLLOW_LINE;
unsigned long actionStartMillis = 0;

// yaw target for turn actions
float targetYaw = 0.0;
float yawTolerance = 6.0; // degrees tolerance when finishing a turn

// utility
const int PWM_MAX = 220;
const int MIN_MOTOR_WHEN_MOVING = 40; // ensure motors get minimal PWM to move

// timings for sensor printing etc (non-blocking)
unsigned long lastSensorPrint = 0;
unsigned long lastMPUPrint = 0;

// Adafruit_TCS34725 tcs = Adafruit_TCS34725(
//   TCS34725_INTEGRATIONTIME_50MS,
//   TCS34725_GAIN_4X
// );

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

  // Set pin modes
  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);

  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);

  ledcWrite(motorPWMA, 0);
  ledcWrite(motorPWMB, 0);

  // // MPU
  // Wire.begin(SDA_PIN, SCL_PIN);
  // Wire.setClock(400000);
  // byte status = mpu.begin();
  // Serial.print("MPU6050 status: "); Serial.println(status);
  // while (status != 0) {
  //   Serial.println("MPU6050 not connected!");
  //   delay(1000);
  //   status = mpu.begin();
  // }
  // Serial.println("MPU6050 connected.");
  // mpu.calcOffsets();
  // lastMicros = micros();

  // // init angles to accelerometer reading first
  // mpu.update();
  // pitch = mpu.getAccAngleX();
  // roll  = mpu.getAccAngleY();
  // yaw   = 0;

  // // if (!tcs.begin()) {
  // //   Serial.println("TCS34725 NOT FOUND!");
  // //   while (1);
  // // }

  // Serial.println("TCS34725 Ready");

  
}

// -------------------- Main loop (non-blocking) --------------------
void loop() {
  unsigned long now = millis();

  // update MPU at high frequency
  // updateMPU();

  // periodic prints (for debugging)
  // if (now - lastMPUPrint >= 100) {
  //   lastMPUPrint = now;
  //   Serial.print("Pitch: "); Serial.print(pitch, 2);
  //   Serial.print(" | Roll: "); Serial.print(roll, 2);
  //   Serial.print(" | Yaw: "); Serial.print(yaw, 2);
  //   Serial.print("  ");
  //   Serial.println();
  // }
  

  // // read sensors at ~50ms
  // static unsigned long lastSensorRead = 0;
  // if (now - lastSensorRead >= 50) {
  //   lastSensorRead = now;
  //   readSensors();
  //   if (now - lastSensorPrint >= 200) {
  //     lastSensorPrint = now;
  //     // Serial.print("Sensors: ");
  //     // for (int i = 0; i < 7; i++) {
  //     //   Serial.print(sensorRaw[i]); Serial.print(" ");
  //     // }
  //     // Serial.println();
  //   }
  // }

  // // ================= Decision logic sorted by priority =================
  // // If currently performing a yaw-based turn or reversal, keep doing it until complete.
  // if (robotState == TURN_LEFT || robotState == TURN_RIGHT || robotState == U_TURN) {
  //   float diff = angleDiff(targetYaw, yaw);
  //   // Use proportional control for turning speed reduction close to target
  //   float absDiff = fabs(diff);
  //   int turnPWM = 150; // base turning power
  //   if (absDiff < 25) {
  //     turnPWM = 90; // slow down when close
  //   }
  //   if (robotState == TURN_LEFT) {
  //     // diff will be negative approaching 0
  //     // turn left in place while diff not within tolerance
  //     if (fabs(diff) > yawTolerance) {
  //       motorsTurnLeftInPlace(turnPWM);
  //     } else {
  //       motorsStop();
  //       robotState = FOLLOW_LINE;
  //       // reset PID integral to avoid jump
  //       integral = 0;
  //       lastError = 0;
  //       delay(50); // small settle
  //     }
  //   } else if (robotState == TURN_RIGHT) {
  //     if (fabs(diff) > yawTolerance) {
  //       motorsTurnRightInPlace(turnPWM);
  //     } else {
  //       motorsStop();
  //       robotState = FOLLOW_LINE;
  //       integral = 0;
  //       lastError = 0;
  //       delay(50);
  //     }
  //   } else if (robotState == U_TURN) {
  //     if (fabs(diff) > yawTolerance) {
  //       motorsTurnLeftInPlace(160);
  //     } else {
  //       motorsStop();
  //       robotState = FOLLOW_LINE;
  //       integral = 0;
  //       lastError = 0;
  //       delay(50);
  //     }
  //   }
  //   return; // skip rest while turning
  // }

  // // REVERSE_BACK state: reverse for a short time then do U-turn
  // if (robotState == REVERSE_BACK) {
  //   if (millis() - actionStartMillis < 450) {
  //     // reverse slowly
  //     motorsBackwardPWM(150, 150);
  //   } else {
  //     motorsStop();
  //     delay(40);
  //     startUTurn();
  //   }
  //   return;
  // }

  // // If line lost: dashed vs dead-end
  // if (isLineLost()) {
  //   if (isDashedShortLoss()) {
  //     // if dashed: keep moving last direction using yaw stabilization
  //     // we simply continue last state: keep motors forward small power
  //     motorsForwardPWM(speedA / 2, speedB / 2);
  //     return;
  //   } else {
  //     // more prolonged loss -> dead end or need to search
  //     // treat as dead end: reverse and U-turn
  //     handleDeadEnd();
  //     return;
  //   }
  // } else {
  //   // line present: reset lost timer
  //   lostStartMillis = 0;
  // }

  // // now check junctions and turns
  // if (isDeadEnd()) {
  //   handleDeadEnd();
  //   return;
  // }

  // if (isTJunction()) {
  //   // For demo: choose to continue straight if center strong, else prefer left/right
  //   // Here: we go straight (i.e., continue followLine)
  //   // But you may implement decision logic (e.g., map storage) here.
  //   Serial.println("T-Junction detected (keeping straight).");
  //   // optionally you can slow slightly
  //   followLineStep();
  //   return;
  // }

  // if (isLeft90Turn()) {
  //   Serial.println("90deg Left detected.");
  //   startTurnLeft90();
  //   return;
  // }

  // if (isRight90Turn()) {
  //   Serial.println("90deg Right detected.");
  //   startTurnRight90();
  //   return;
  // }

  // default: follow line with PID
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

  // final: follow
  // followLineStep();
  motorstest();
  // startTurnRight90();
  // getdistances();
}
