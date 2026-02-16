#include <Wire.h>
#include <Adafruit_MPU6050.h>

// ==================== PIN DEFINITIONS ==================== //
const int motorAIN1 = 27;
const int motorAIN2 = 26;
const int motorPWMA = 14;
const int motorBIN1 = 25;
const int motorBIN2 = 33;
const int motorPWMB = 32;

#define LEFT_MOTOR  0
#define RIGHT_MOTOR 1

// --- Line Following Sensor Array (7 Sensors) ---
const int lineSensorPins[7] = {34, 35, 32, 33, 25, 26, 27};
int lineSensorValues[7];

// --- Ultrasonic Sensors ---
const int wallSensorLeftTrig = 23;
const int wallSensorLeftEcho = 22;
const int wallSensorCenterTrig = 18;
const int wallSensorCenterEcho = 5;
const int wallSensorRightTrig = 4;
const int wallSensorRightEcho = 2;

// MPU6050 IMU
Adafruit_MPU6050 imu;

// ==================== PID VARIABLES ==================== //
float Kp = 0.5;
float Ki = 0.01;
float Kd = 1.0;

unsigned long currentTime, previousTime;
float elapsedTime;
float error, lastError;
float cumError, rateError;

int baseSpeed = 100;
int maxSpeed = 180;

// ==================== TASK STATES ==================== //
enum MainStates { TASK_1, TASK_2, TASK_3, TASK_4, TASK_5, FINISHED };
MainStates currentState = TASK_1;

// ==================== SETUP ==================== //
void setup() {
  Serial.begin(115200);
  Serial.println("🔹 Xbotix Robot Initializing...");

  // Motor pins
  pinMode(motorAIN1, OUTPUT);
  pinMode(motorAIN2, OUTPUT);
  pinMode(motorPWMA, OUTPUT);
  pinMode(motorBIN1, OUTPUT);
  pinMode(motorBIN2, OUTPUT);
  pinMode(motorPWMB, OUTPUT);

  // Ultrasonic pins
  pinMode(wallSensorLeftTrig, OUTPUT);
  pinMode(wallSensorLeftEcho, INPUT);
  pinMode(wallSensorCenterTrig, OUTPUT);
  pinMode(wallSensorCenterEcho, INPUT);
  pinMode(wallSensorRightTrig, OUTPUT);
  pinMode(wallSensorRightEcho, INPUT);

  Wire.begin();
  if (imu.begin()) {
    Serial.println("✅ MPU-6050 IMU found.");
    imu.setAccelerometerRange(MPU6050_RANGE_8_G);
    imu.setGyroRange(MPU6050_RANGE_500_DEG);
    imu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  } else {
    Serial.println("❌ ERROR: MPU-6050 IMU not found!");
    while (1);
  }

  Serial.println("✅ Initialization complete.");
}

// ==================== MAIN LOOP ==================== //
void loop() {
  switch (currentState) {
    case TASK_1:
      Serial.println("\n--- TASK 1: Finding and Placing Cubes ---");
      runTask1();
      currentState = TASK_2;
      break;
    case TASK_2:
      Serial.println("\n--- TASK 2: Reading Quantum Towers ---");
      runTask2();
      currentState = TASK_3;
      break;
    case TASK_3:
      Serial.println("\n--- TASK 3: Collecting Balls ---");
      runTask3();
      currentState = TASK_4;
      break;
    case TASK_4:
      Serial.println("\n--- TASK 4: Math and Throwing ---");
      runTask4();
      currentState = TASK_5;
      break;
    case TASK_5:
      Serial.println("\n--- TASK 5: Final Battery Placement ---");
      runTask5();
      currentState = FINISHED;
      break;
    case FINISHED:
      Serial.println("\n✅ All tasks complete!");
      celebrate();
      while (true);
      break;
    default:
      stopMotors();
      Serial.println("❌ ERROR: Invalid state!");
      delay(1000);
      break;
  }
  delay(1000);
}

// ==================== LINE SENSOR FUNCTIONS ==================== //
void readLineSensors() {
  for (int i = 0; i < 7; i++) {
    lineSensorValues[i] = analogRead(lineSensorPins[i]);
  }
}

int calculateError() {
  readLineSensors();
  float weightedSum = 0;
  float sum = 0;
  for (int i = 0; i < 7; i++) {
    int val = map(lineSensorValues[i], 0, 4095, 0, 1); // Normalize 0-1
    weightedSum += (i - 3) * val;
    sum += val;
  }
  if (sum == 0) return lastError;
  else if (sum == 7) return 0;
  else return (int)(weightedSum / sum);
}

// ==================== MOTOR FUNCTIONS ==================== //
void setMotorSpeed(int motor, int speed) {
  bool forward = (speed >= 0);
  speed = constrain(abs(speed), 0, maxSpeed);

  if (motor == LEFT_MOTOR) {
    digitalWrite(motorAIN1, forward ? HIGH : LOW);
    digitalWrite(motorAIN2, forward ? LOW : HIGH);
    analogWrite(motorPWMA, speed);
  } else {
    digitalWrite(motorBIN1, forward ? HIGH : LOW);
    digitalWrite(motorBIN2, forward ? LOW : HIGH);
    analogWrite(motorPWMB, speed);
  }
}

void stopMotors() {
  analogWrite(motorPWMA, 0);
  analogWrite(motorPWMB, 0);
  digitalWrite(motorAIN1, LOW);
  digitalWrite(motorAIN2, LOW);
  digitalWrite(motorBIN1, LOW);
  digitalWrite(motorBIN2, LOW);
}

// ==================== PID LINE FOLLOWING ==================== //
void followLine() {
  error = calculateError();
  currentTime = millis();
  elapsedTime = (float)(currentTime - previousTime);

  float Pout = Kp * error;
  cumError += error * elapsedTime;
  float Iout = Ki * cumError;
  rateError = (error - lastError) / elapsedTime;
  float Dout = Kd * rateError;

  float output = Pout + Iout + Dout;

  int leftSpeed = baseSpeed + output;
  int rightSpeed = baseSpeed - output;

  leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
  rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

  setMotorSpeed(LEFT_MOTOR, leftSpeed);
  setMotorSpeed(RIGHT_MOTOR, rightSpeed);

  lastError = error;
  previousTime = currentTime;
}

// ==================== ULTRASONIC FUNCTIONS ==================== //
long readUltrasonic(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  long duration = pulseIn(echo, HIGH, 30000);
  return duration * 0.034 / 2;
}

void printUltrasonicData() {
  Serial.print("Left: "); Serial.print(readUltrasonic(wallSensorLeftTrig, wallSensorLeftEcho)); Serial.print(" cm, ");
  Serial.print("Center: "); Serial.print(readUltrasonic(wallSensorCenterTrig, wallSensorCenterEcho)); Serial.print(" cm, ");
  Serial.print("Right: "); Serial.println(readUltrasonic(wallSensorRightTrig, wallSensorRightEcho));
}

// ==================== IMU ==================== //
void printIMUData() {
  sensors_event_t a, g, temp;
  imu.getEvent(&a, &g, &temp);

  Serial.print("Accel X="); Serial.print(a.acceleration.x);
  Serial.print(" Y="); Serial.print(a.acceleration.y);
  Serial.print(" Z="); Serial.println(a.acceleration.z);

  Serial.print("Gyro X="); Serial.print(g.gyro.x);
  Serial.print(" Y="); Serial.print(g.gyro.y);
  Serial.print(" Z="); Serial.println(g.gyro.z);
}

// ==================== TASK FUNCTIONS ==================== //
void runTask1() { followLine(); }
void runTask2() { printUltrasonicData(); }
void runTask3() { printIMUData(); }
void runTask4() { /* Your code here */ }
void runTask5() { printUltrasonicData(); }

void celebrate() { Serial.println("🎉 Celebration Mode!"); }
