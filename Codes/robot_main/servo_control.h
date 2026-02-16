// ============================================================================
// 🔴 FILE 7: servo_control.h (4 SERVO MOTORS)
// ============================================================================

#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "config.h"
#include <ESP32Servo.h>

Servo servo_arm, servo_button, servo_throw, servo_ball_bin;

// Servo angle values (adjust based on your mechanism)
#define ARM_OPEN_ANGLE 45
#define ARM_CLOSE_ANGLE 135
#define ARM_NEUTRAL_ANGLE 90

#define BUTTON_RETRACTED 0
#define BUTTON_PRESSED 90

#define THROW_COCKED 0
#define THROW_FIRED 90

#define BIN_CLOSED 0
#define BIN_OPEN 90

void servo_init() {
  servo_arm.attach(SERVO_ARM_PIN, 500, 2400);
  servo_button.attach(SERVO_BUTTON_PIN, 500, 2400);
  servo_throw.attach(SERVO_THROW_PIN, 500, 2400);
  servo_ball_bin.attach(SERVO_BALL_BIN_PIN, 500, 2400);
  
  servo_arm.write(ARM_NEUTRAL_ANGLE);
  servo_button.write(BUTTON_RETRACTED);
  servo_throw.write(THROW_COCKED);
  servo_ball_bin.write(BIN_CLOSED);
  
  delay(500);
}

// Arm gripper functions
void arm_open() {
  servo_arm.write(ARM_OPEN_ANGLE);
  delay(300);
}

void arm_close() {
  servo_arm.write(ARM_CLOSE_ANGLE);
  delay(300);
}

void arm_neutral() {
  servo_arm.write(ARM_NEUTRAL_ANGLE);
  delay(300);
}

// Button pusher functions
void button_push() {
  servo_button.write(BUTTON_PRESSED);
  delay(BUTTON_PRESS_TIME);
  servo_button.write(BUTTON_RETRACTED);
  delay(200);
}

// Thrower launch functions
void thrower_fire() {
  servo_throw.write(THROW_FIRED);
  delay(100);
  servo_throw.write(THROW_COCKED);
  delay(300);
}

// Ball bin door functions
void ball_bin_open() {
  servo_ball_bin.write(BIN_OPEN);
  delay(300);
}

void ball_bin_close() {
  servo_ball_bin.write(BIN_CLOSED);
  delay(300);
}

void servo_test() {
  Serial.println("\n🧪 SERVO TEST");
  
  Serial.println("  Arm test...");
  arm_open();
  delay(500);
  arm_close();
  delay(500);
  arm_neutral();
  
  Serial.println("  Button test...");
  button_push();
  
  Serial.println("  Thrower test...");
  thrower_fire();
  
  Serial.println("  Ball bin test...");
  ball_bin_open();
  delay(500);
  ball_bin_close();
  
  Serial.println("  ✓ Servo test complete\n");
}

#endif
