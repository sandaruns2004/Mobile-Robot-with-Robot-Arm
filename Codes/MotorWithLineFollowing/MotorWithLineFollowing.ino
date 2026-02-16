#include <Wire.h>
#include <MPU6050_light.h>

// -------------------- Line Sensors --------------------
const int lineSensorPins[7] = {1, 2, 3, 4, 5, 6, 7};

// -------------------- Motors --------------------
const int motorAIN1 = 15;
const int motorAIN2 = 16;
const int motorPWMA  = 17;
const int motorBIN1 = 18;
const int motorBIN2 = 19;
const int motorPWMB  = 20;

// PWM channels for ESP32
const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int pwmFreq = 5000;
const int pwmResolution = 8;

// -------------------- MPU6050 --------------------
#define SDA_PIN 8
#define SCL_PIN 9

MPU6050 mpu(Wire);
float alpha = 0.95;  
float dt = 0.01;

float pitch = 0;
float roll  = 0;
float yaw   = 0;

int baseSpeed = 220;

int speedA = baseSpeed * 1.0;  // 200 rpm motor
int speedB = baseSpeed * 0.8;  // 100 rpm motor

unsigned long lastMicros;

// -------------------- Setup --------------------
void setup() {
  Serial.begin(115200);
  delay(2000);

  // --- Line Sensors ---
  for (int i = 0; i < 7; i++) {
    pinMode(lineSensorPins[i], INPUT);
  }

  // --- Motors ---
  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);

  ledcAttachChannel(motorPWMA, pwmFreq, pwmResolution, pwmChannelA);
  ledcAttachChannel(motorPWMB, pwmFreq, pwmResolution, pwmChannelB);

  ledcWrite(motorPWMA, 0);
  ledcWrite(motorPWMB, 0);

  // --- MPU6050 ---
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // fast I2C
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
}

// -------------------- Functions --------------------
void computeAngles(float dt) {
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

void motorsForward(int speedA, int speedB) {
  digitalWrite(motorAIN1, HIGH);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, HIGH);
  digitalWrite(motorBIN2, LOW);
  ledcWrite(motorPWMA, speedA);
  ledcWrite(motorPWMB, speedB);
}

void motorsBackward(int speedA, int speedB) {
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, HIGH);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, HIGH);
  ledcWrite(motorPWMA, speedA);
  ledcWrite(motorPWMB, speedB);
}

void motorsStop() {
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, LOW);
  ledcWrite(motorPWMA, 0);
  ledcWrite(motorPWMB, 0);
}

// -------------------- Loop --------------------
// Timers
unsigned long lastSensorTime = 0;
unsigned long lastMPUTime = 0;
unsigned long lastMotorTime = 0;

// Motor step state
int motorState = 0;   // 0 = forward 2s, 1 = backward 2s, 2 = stop 1s

void loop() {

  unsigned long nowMillis = millis();
  unsigned long nowMicros = micros();

  // ----------------------------------------------------
  // 1) READ LINE SENSORS EVERY 50 ms
  // ----------------------------------------------------
  if (nowMillis - lastSensorTime >= 50) {
    lastSensorTime = nowMillis;

    Serial.println("Line Sensors:");
    for (int i = 0; i < 7; i++) {
      int val = analogRead(lineSensorPins[i]);
      Serial.print("S"); Serial.print(i);
      Serial.print(": "); Serial.print(val); Serial.print("  ");
    }
    Serial.println();
  }

  // ----------------------------------------------------
  // 2) MPU6050 UPDATE EVERY LOOP (HIGH SPEED)
  // ----------------------------------------------------
  dt = (nowMicros - lastMicros) / 1000000.0;
  lastMicros = nowMicros;

  computeAngles(dt);

  if (nowMillis - lastMPUTime >= 50) {
    lastMPUTime = nowMillis;
    Serial.print("Pitch: "); Serial.print(pitch, 2);
    Serial.print(" | Roll: "); Serial.print(roll, 2);
    Serial.print(" | Yaw: "); Serial.println(yaw, 2);
  }

  // ----------------------------------------------------
  // 3) MOTOR TEST SEQUENCE (NON BLOCKING)
  // ----------------------------------------------------
  if (motorState == 0) {
    motorsForward(speedA, speedB);
    if (nowMillis - lastMotorTime >= 2000) {
      lastMotorTime = nowMillis;
      motorState = 1;
    }
  }
  else if (motorState == 1) {
    motorsBackward(speedA, speedB);
    if (nowMillis - lastMotorTime >= 2000) {
      lastMotorTime = nowMillis;
      motorState = 2;
    }
  }
  else if (motorState == 2) {
    motorsStop();
    if (nowMillis - lastMotorTime >= 1000) {
      lastMotorTime = nowMillis;
      motorState = 0;   // Repeat again
    }
  }

}

