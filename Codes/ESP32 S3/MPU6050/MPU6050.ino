#include <Wire.h>
#include <MPU6050_light.h>

MPU6050 mpu(Wire);

// I2C pins (ESP32-S3 safe)
#define SDA_PIN 8
#define SCL_PIN 9

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("=== MPU6050 RAW + FUSED ANGLES (No Calibration) ===");

  Wire.begin(SDA_PIN, SCL_PIN);      // Initialize I2C
  Wire.setClock(400000);             // Fast I2C

  byte status = mpu.begin();
  Serial.print("MPU6050 status: ");
  Serial.println(status);
  while (status != 0) {
    Serial.println("MPU6050 not connected!");
    delay(1000);
  }

  Serial.println("MPU6050 connected. Skipping calibration...");
}

void loop() {
  mpu.update();

  Serial.println("====================================");
  Serial.println("RAW SENSOR DATA:");

  Serial.print("Accel (g): ");
  Serial.print("X="); Serial.print(mpu.getAccX(), 3);
  Serial.print(" Y="); Serial.print(mpu.getAccY(), 3);
  Serial.print(" Z="); Serial.println(mpu.getAccZ(), 3);

  Serial.print("Gyro (deg/s): ");
  Serial.print("X="); Serial.print(mpu.getGyroX(), 3);
  Serial.print(" Y="); Serial.print(mpu.getGyroY(), 3);
  Serial.print(" Z="); Serial.println(mpu.getGyroZ(), 3);

  Serial.print("Temperature: ");
  Serial.print(mpu.getTemp(), 2);
  Serial.println(" °C");

  Serial.println("------------------------------------");
  Serial.println("COMPUTED ANGLES (after fusion):");
  Serial.print("Angle X (Pitch): "); Serial.print(mpu.getAngleX(), 2); Serial.println(" °");
  Serial.print("Angle Y (Roll):  "); Serial.print(mpu.getAngleY(), 2); Serial.println(" °");
  Serial.print("Angle Z (Yaw):   "); Serial.print(mpu.getAngleZ(), 2); Serial.println(" °");

  Serial.println("====================================\n");
  delay(500);
}
