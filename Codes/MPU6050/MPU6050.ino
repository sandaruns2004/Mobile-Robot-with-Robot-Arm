#include <Wire.h>
#include <MPU6050_light.h>

#define SDA_PIN 8
#define SCL_PIN 9

MPU6050 mpu(Wire);

// Complementary filter parameters
float alpha = 0.95;  // gyro weight
float dt = 0.01;     // initial loop interval

// Filtered angles
float pitch = 0;
float roll  = 0;
float yaw   = 0;

unsigned long lastMicros;

void setup() {
  Serial.begin(115200);
  delay(2000);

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

  // Optional offsets to reduce initial drift
  mpu.calcOffsets();

  lastMicros = micros();
}

void computeAngles(float dt) {
  mpu.update();

  // Accelerometer angles
  float accPitch = mpu.getAccAngleX();
  float accRoll  = mpu.getAccAngleY();

  // Gyro rates in deg/s
  float gyroPitchRate = mpu.getGyroX();
  float gyroRollRate  = mpu.getGyroY();
  float gyroYawRate   = mpu.getGyroZ();

  // Complementary filter
  pitch = alpha * (pitch + gyroPitchRate * dt) + (1 - alpha) * accPitch;
  roll  = alpha * (roll  + gyroRollRate  * dt) + (1 - alpha) * accRoll;
  yaw   = yaw + gyroYawRate * dt; // yaw drifts, no magnetometer

  // Optional: limit yaw drift spikes
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
}

void loop() {
  // Compute dt
  unsigned long nowMicros = micros();
  dt = (nowMicros - lastMicros) / 1000000.0;
  lastMicros = nowMicros;

  // Compute angles
  computeAngles(dt);

  // Print filtered angles
  Serial.print("Pitch: "); Serial.print(pitch, 2);
  Serial.print(" | Roll: "); Serial.print(roll, 2);
  Serial.print(" | Yaw: "); Serial.println(yaw, 2);

  delay(20); // 50 Hz update
}
