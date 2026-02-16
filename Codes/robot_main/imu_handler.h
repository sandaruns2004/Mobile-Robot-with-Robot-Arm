// ============================================================================
// 🔴 FILE 6: imu_handler.h (MPU6050 ACCELEROMETER & GYRO)
// ============================================================================

#ifndef IMU_HANDLER_H
#define IMU_HANDLER_H

#include "config.h"
#include <Wire.h>

#define MPU6050_ADDR 0x68
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_GYRO_XOUT_H 0x43
#define MPU6050_PWR_MGMT_1 0x6B
#define MPU6050_CONFIG 0x1A

float accel_x = 0, accel_y = 0, accel_z = 0;
float gyro_x = 0, gyro_y = 0, gyro_z = 0;
float pitch = 0, roll = 0;
float angle_x = 0, angle_y = 0;
unsigned long imu_last_time = 0;

void imu_init() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_PWR_MGMT_1);
  Wire.write(0);
  Wire.endTransmission();
  
  delay(100);
  
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_CONFIG);
  Wire.write(0x00);
  Wire.endTransmission();
  
  imu_last_time = millis();
}

void imu_read_raw() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_ACCEL_XOUT_H);
  Wire.endTransmission();
  Wire.requestFrom(MPU6050_ADDR, 14);
  
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); 
  Wire.read();
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  int16_t gz = (Wire.read() << 8) | Wire.read();
  
  accel_x = ax / 16384.0;
  accel_y = ay / 16384.0;
  accel_z = az / 16384.0;
  
  gyro_x = gx / 131.0;
  gyro_y = gy / 131.0;
  gyro_z = gz / 131.0;
}

void imu_update() {
  imu_read_raw();
  
  unsigned long current_time = millis();
  float dt = (current_time - imu_last_time) / 1000.0;
  imu_last_time = current_time;
  
  pitch = atan2(accel_x, sqrt(accel_y * accel_y + accel_z * accel_z)) * 57.3;
  roll = atan2(accel_y, sqrt(accel_x * accel_x + accel_z * accel_z)) * 57.3;
  
  angle_x += gyro_x * dt;
  angle_y += gyro_y * dt;
}

bool imu_on_slope() {
  return abs(pitch) > 8 || abs(roll) > 8;
}

void imu_print() {
  Serial.print("Pitch:");
  Serial.print(pitch);
  Serial.print(" Roll:");
  Serial.print(roll);
  Serial.print(" | GX:");
  Serial.print(gyro_x);
  Serial.print(" GY:");
  Serial.println(gyro_y);
}

#endif